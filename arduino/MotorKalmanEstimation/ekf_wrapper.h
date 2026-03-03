/*
 * EKF Wrapper for Motor Parameter Estimation
 *
 * Wraps CasADi-generated C code with C++ interface
 * Handles all matrix operations for Extended Kalman Filter
 */

#ifndef EKF_WRAPPER_H
#define EKF_WRAPPER_H

#include "motor_ekf.h"
#include "matrix_ops.h"

class MotorEKF {
private:
  static const int N_STATES = 7;
  static const int N_MEAS = 2;
  static const int N_INPUTS = 2;

  float x[N_STATES];      // State estimate
  float P[N_STATES][N_STATES];  // Error covariance

  // Process and measurement noise covariances
  float Q[N_STATES][N_STATES];
  float R[N_MEAS][N_MEAS];

  // Motor constants
  float J, b, G;

  // Temporary matrices for computations
  float F[N_STATES][N_STATES];
  float H[N_MEAS][N_STATES];
  float temp_state[N_STATES];
  float temp_meas[N_MEAS];
  float temp_nn[N_STATES][N_STATES];
  float temp_nm[N_STATES][N_MEAS];
  float temp_mm[N_MEAS][N_MEAS];

public:
  MotorEKF(float rotor_inertia, float damping, float gearbox) {
    J = rotor_inertia;
    b = damping;
    G = gearbox;

    // Initialize default noise covariances
    setDefaultNoiseCovariances();
  }

  void initialize(float x0[N_STATES], float P0_diag[N_STATES]) {
    // Initialize state
    for (int i = 0; i < N_STATES; i++) {
      x[i] = x0[i];
    }

    // Initialize covariance (diagonal)
    for (int i = 0; i < N_STATES; i++) {
      for (int j = 0; j < N_STATES; j++) {
        P[i][j] = (i == j) ? P0_diag[i] : 0.0;
      }
    }
  }

  void setDefaultNoiseCovariances() {
    // Process noise Q (diagonal)
    float Q_diag[N_STATES] = {
      1e-4,   // theta
      1e-2,   // omega
      1e-2,   // i
      1e-7,   // R
      1e-9,   // L
      1e-8,   // Ke
      1e-8    // Kt
    };

    for (int i = 0; i < N_STATES; i++) {
      for (int j = 0; j < N_STATES; j++) {
        Q[i][j] = (i == j) ? Q_diag[i] : 0.0;
      }
    }

    // Measurement noise R (diagonal)
    float R_diag[N_MEAS] = {
      0.01 * 0.01,  // theta (rad)
      0.05 * 0.05   // i (A)
    };

    for (int i = 0; i < N_MEAS; i++) {
      for (int j = 0; j < N_MEAS; j++) {
        R[i][j] = (i == j) ? R_diag[i] : 0.0;
      }
    }
  }

  void step(float u[N_INPUTS], float z[N_MEAS], float dt) {
    // Prediction step
    predict(u, dt);

    // Update step
    update(z);
  }

  void predict(float u[N_INPUTS], float dt) {
    // Predict state: x_pred = f(x, u)
    const casadi_real* arg[2] = {x, u};
    casadi_real* res[1] = {temp_state};
    dynamics(arg, res, nullptr, nullptr, 0);

    // Copy predicted state
    for (int i = 0; i < N_STATES; i++) {
      x[i] = temp_state[i];
    }

    // Apply parameter constraints
    x[3] = constrain(x[3], 0.1, 100.0);   // R: 0.1 to 100 Ω
    x[4] = constrain(x[4], 1e-6, 1.0);    // L: 1 μH to 1 H
    x[5] = constrain(x[5], 0.01, 10.0);   // Ke: 0.01 to 10 V·s/rad
    x[6] = constrain(x[6], 0.01, 10.0);   // Kt: 0.01 to 10 N·m/A

    // Compute Jacobian F
    casadi_real F_flat[N_STATES * N_STATES];
    res[0] = F_flat;
    jacobian_F(arg, res, nullptr, nullptr, 0);

    // Reshape F from flat array
    for (int i = 0; i < N_STATES; i++) {
      for (int j = 0; j < N_STATES; j++) {
        F[i][j] = F_flat[i * N_STATES + j];
      }
    }

    // Predict covariance: P = F*P*F' + Q
    matrix_multiply_nn(F, P, temp_nn);
    matrix_multiply_nn_nt(temp_nn, F, P);
    matrix_add_nn(P, Q, P);
  }

  void update(float z[N_MEAS]) {
    // Compute measurement Jacobian H
    const casadi_real* arg[1] = {x};
    casadi_real H_flat[N_MEAS * N_STATES];
    casadi_real* res[1] = {H_flat};
    jacobian_H(arg, res, nullptr, nullptr, 0);

    // Reshape H from flat array
    for (int i = 0; i < N_MEAS; i++) {
      for (int j = 0; j < N_STATES; j++) {
        H[i][j] = H_flat[i * N_STATES + j];
      }
    }

    // Predicted measurement: h = h(x)
    casadi_real h[N_MEAS];
    res[0] = h;
    measurement(arg, res, nullptr, nullptr, 0);

    // Innovation: y = z - h
    float innovation[N_MEAS];
    for (int i = 0; i < N_MEAS; i++) {
      innovation[i] = z[i] - h[i];
    }

    // Innovation covariance: S = H*P*H' + R
    float S[N_MEAS][N_MEAS];
    matrix_multiply_mn(H, P, temp_nm);  // temp_nm = H*P
    matrix_multiply_mn_nt(temp_nm, H, S);  // S = H*P*H'
    matrix_add_mm(S, R, S);  // S = H*P*H' + R

    // Kalman gain: K = P*H' * inv(S)
    float K[N_STATES][N_MEAS];
    float S_inv[N_MEAS][N_MEAS];
    matrix_inverse_2x2(S, S_inv);  // Invert 2x2 matrix
    matrix_multiply_n_mt(P, H, temp_nm);  // temp_nm = P*H'
    matrix_multiply_nm(temp_nm, S_inv, K);  // K = P*H' * inv(S)

    // Update state: x = x + K*innovation
    for (int i = 0; i < N_STATES; i++) {
      for (int j = 0; j < N_MEAS; j++) {
        x[i] += K[i][j] * innovation[j];
      }
    }

    // Apply parameter constraints again after update
    x[3] = constrain(x[3], 0.1, 100.0);   // R
    x[4] = constrain(x[4], 1e-6, 1.0);    // L
    x[5] = constrain(x[5], 0.01, 10.0);   // Ke
    x[6] = constrain(x[6], 0.01, 10.0);   // Kt

    // Update covariance: P = (I - K*H) * P
    float I_KH[N_STATES][N_STATES];
    matrix_multiply_nm(K, H, temp_nn);  // temp_nn = K*H
    matrix_identity(I_KH);
    matrix_subtract_nn(I_KH, temp_nn, I_KH);  // I_KH = I - K*H
    matrix_multiply_nn(I_KH, P, temp_nn);  // temp_nn = (I - K*H)*P
    matrix_copy_nn(temp_nn, P);  // P = temp_nn
  }

  float getState(int index) {
    return x[index];
  }

  void getStateVector(float x_out[N_STATES]) {
    for (int i = 0; i < N_STATES; i++) {
      x_out[i] = x[i];
    }
  }

private:
  float constrain(float val, float min_val, float max_val) {
    if (val < min_val) return min_val;
    if (val > max_val) return max_val;
    return val;
  }

  // Matrix operation wrappers
  void matrix_identity(float mat[N_STATES][N_STATES]) {
    for (int i = 0; i < N_STATES; i++) {
      for (int j = 0; j < N_STATES; j++) {
        mat[i][j] = (i == j) ? 1.0 : 0.0;
      }
    }
  }

  void matrix_copy_nn(float src[N_STATES][N_STATES], float dst[N_STATES][N_STATES]) {
    for (int i = 0; i < N_STATES; i++) {
      for (int j = 0; j < N_STATES; j++) {
        dst[i][j] = src[i][j];
      }
    }
  }

  void matrix_add_nn(float A[N_STATES][N_STATES], float B[N_STATES][N_STATES],
                     float C[N_STATES][N_STATES]) {
    for (int i = 0; i < N_STATES; i++) {
      for (int j = 0; j < N_STATES; j++) {
        C[i][j] = A[i][j] + B[i][j];
      }
    }
  }

  void matrix_subtract_nn(float A[N_STATES][N_STATES], float B[N_STATES][N_STATES],
                          float C[N_STATES][N_STATES]) {
    for (int i = 0; i < N_STATES; i++) {
      for (int j = 0; j < N_STATES; j++) {
        C[i][j] = A[i][j] - B[i][j];
      }
    }
  }

  void matrix_add_mm(float A[N_MEAS][N_MEAS], float B[N_MEAS][N_MEAS],
                     float C[N_MEAS][N_MEAS]) {
    for (int i = 0; i < N_MEAS; i++) {
      for (int j = 0; j < N_MEAS; j++) {
        C[i][j] = A[i][j] + B[i][j];
      }
    }
  }

  void matrix_multiply_nn(float A[N_STATES][N_STATES], float B[N_STATES][N_STATES],
                          float C[N_STATES][N_STATES]) {
    for (int i = 0; i < N_STATES; i++) {
      for (int j = 0; j < N_STATES; j++) {
        C[i][j] = 0;
        for (int k = 0; k < N_STATES; k++) {
          C[i][j] += A[i][k] * B[k][j];
        }
      }
    }
  }

  void matrix_multiply_nn_nt(float A[N_STATES][N_STATES], float B[N_STATES][N_STATES],
                             float C[N_STATES][N_STATES]) {
    for (int i = 0; i < N_STATES; i++) {
      for (int j = 0; j < N_STATES; j++) {
        C[i][j] = 0;
        for (int k = 0; k < N_STATES; k++) {
          C[i][j] += A[i][k] * B[j][k];  // B transposed
        }
      }
    }
  }

  void matrix_multiply_mn(float A[N_MEAS][N_STATES], float B[N_STATES][N_STATES],
                          float C[N_STATES][N_MEAS]) {
    for (int i = 0; i < N_MEAS; i++) {
      for (int j = 0; j < N_STATES; j++) {
        C[j][i] = 0;  // Note: storing transpose
        for (int k = 0; k < N_STATES; k++) {
          C[j][i] += A[i][k] * B[k][j];
        }
      }
    }
  }

  void matrix_multiply_mn_nt(float A[N_STATES][N_MEAS], float B[N_MEAS][N_STATES],
                             float C[N_MEAS][N_MEAS]) {
    for (int i = 0; i < N_MEAS; i++) {
      for (int j = 0; j < N_MEAS; j++) {
        C[i][j] = 0;
        for (int k = 0; k < N_STATES; k++) {
          C[i][j] += A[k][i] * B[j][k];  // B transposed
        }
      }
    }
  }

  void matrix_multiply_n_mt(float A[N_STATES][N_STATES], float B[N_MEAS][N_STATES],
                            float C[N_STATES][N_MEAS]) {
    for (int i = 0; i < N_STATES; i++) {
      for (int j = 0; j < N_MEAS; j++) {
        C[i][j] = 0;
        for (int k = 0; k < N_STATES; k++) {
          C[i][j] += A[i][k] * B[j][k];  // B transposed
        }
      }
    }
  }

  void matrix_multiply_nm(float A[N_STATES][N_MEAS], float B[N_MEAS][N_MEAS],
                          float C[N_STATES][N_MEAS]) {
    for (int i = 0; i < N_STATES; i++) {
      for (int j = 0; j < N_MEAS; j++) {
        C[i][j] = 0;
        for (int k = 0; k < N_MEAS; k++) {
          C[i][j] += A[i][k] * B[k][j];
        }
      }
    }
  }

  void matrix_inverse_2x2(float A[N_MEAS][N_MEAS], float inv[N_MEAS][N_MEAS]) {
    // For 2x2 matrix only
    float det = A[0][0] * A[1][1] - A[0][1] * A[1][0];
    float inv_det = 1.0 / det;

    inv[0][0] =  A[1][1] * inv_det;
    inv[0][1] = -A[0][1] * inv_det;
    inv[1][0] = -A[1][0] * inv_det;
    inv[1][1] =  A[0][0] * inv_det;
  }
};

#endif // EKF_WRAPPER_H
