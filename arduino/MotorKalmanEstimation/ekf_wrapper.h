/*
 * Simple EKF Wrapper - All matrix operations done by CasADi
 *
 * This is a thin wrapper around CasADi-generated functions.
 * No manual matrix operations needed!
 *
 * ===================================================================
 * PARAMETER CONSTRAINTS (easy to adjust for your motor!)
 * ===================================================================
 * Modify the R_min, R_max, etc. values below to match your motor specs.
 * These prevent the EKF from converging to unrealistic values.
 */

#ifndef EKF_WRAPPER_H
#define EKF_WRAPPER_H

#include "motor_ekf.h"

class MotorEKF {
private:
  static const int N_STATES = 7;
  static const int N_MEAS = 2;
  static const int N_INPUTS = 2;

  // State and covariance (stored as 1D arrays for CasADi)
  casadi_real x[N_STATES];
  casadi_real P[N_STATES * N_STATES];  // Flattened 7x7 matrix

  // Noise covariances (flattened)
  casadi_real Q[N_STATES * N_STATES];
  casadi_real R[N_MEAS * N_MEAS];

  // ===================================================================
  // PARAMETER BOUNDS - Adjust these for your motor!
  // ===================================================================
  casadi_real R_min = 0.1, R_max = 100.0;      // Resistance (Ω)
  casadi_real L_min = 1e-6, L_max = 1.0;       // Inductance (H)
  casadi_real Ke_min = 0.01, Ke_max = 10.0;    // Back-EMF (V·s/rad)
  casadi_real Kt_min = 0.01, Kt_max = 10.0;    // Torque constant (N·m/A)

public:
  MotorEKF(casadi_real rotor_inertia, casadi_real damping, casadi_real gearbox) {
    // Motor constants are baked into generated code
    // Initialize default noise covariances
    setDefaultNoiseCovariances();
  }

  void initialize(casadi_real x0[N_STATES], casadi_real P0_diag[N_STATES]) {
    // Initialize state
    for (int i = 0; i < N_STATES; i++) {
      x[i] = x0[i];
    }

    // Initialize covariance (diagonal)
    for (int i = 0; i < N_STATES * N_STATES; i++) {
      P[i] = 0.0;
    }
    for (int i = 0; i < N_STATES; i++) {
      P[i * N_STATES + i] = P0_diag[i];  // Diagonal elements
    }
  }

  void setDefaultNoiseCovariances() {
    // Process noise Q (diagonal)
    casadi_real Q_diag[N_STATES] = {
      1e-4,   // theta
      1e-2,   // omega
      1e-2,   // i
      1e-7,   // R
      1e-9,   // L
      1e-8,   // Ke
      1e-8    // Kt
    };

    // Measurement noise R (diagonal)
    casadi_real R_diag[N_MEAS] = {
      0.01 * 0.01,  // theta (rad)
      0.05 * 0.05   // i (A)
    };

    // Fill Q (flattened)
    for (int i = 0; i < N_STATES * N_STATES; i++) {
      Q[i] = 0.0;
    }
    for (int i = 0; i < N_STATES; i++) {
      Q[i * N_STATES + i] = Q_diag[i];
    }

    // Fill R (flattened)
    for (int i = 0; i < N_MEAS * N_MEAS; i++) {
      R[i] = 0.0;
    }
    for (int i = 0; i < N_MEAS; i++) {
      R[i * N_MEAS + i] = R_diag[i];
    }
  }

  void step(casadi_real u[N_INPUTS], casadi_real z[N_MEAS], casadi_real dt) {
    // Temporary storage
    casadi_real x_pred[N_STATES];
    casadi_real P_pred[N_STATES * N_STATES];
    casadi_real x_est[N_STATES];
    casadi_real P_est[N_STATES * N_STATES];
    casadi_real innovation[N_MEAS];
    casadi_real K[N_STATES * N_MEAS];

    // === PREDICTION STEP ===
    // Call CasADi-generated ekf_predict function
    const casadi_real* predict_args[4] = {x, u, P, Q};
    casadi_real* predict_res[2] = {x_pred, P_pred};
    ekf_predict(predict_args, predict_res, nullptr, nullptr, 0);

    // Apply parameter constraints (after prediction)
    constrainParameters(x_pred);

    // === UPDATE STEP ===
    // Call CasADi-generated ekf_update function
    const casadi_real* update_args[4] = {x_pred, P_pred, z, R};
    casadi_real* update_res[4] = {x_est, P_est, innovation, K};
    ekf_update(update_args, update_res, nullptr, nullptr, 0);

    // Apply parameter constraints again (after update)
    constrainParameters(x_est);

    // Copy results back to state
    for (int i = 0; i < N_STATES; i++) {
      x[i] = x_est[i];
    }
    for (int i = 0; i < N_STATES * N_STATES; i++) {
      P[i] = P_est[i];
    }
  }

  casadi_real getState(int index) {
    return x[index];
  }

  void getStateVector(casadi_real x_out[N_STATES]) {
    for (int i = 0; i < N_STATES; i++) {
      x_out[i] = x[i];
    }
  }

  void getCovariance(casadi_real P_out[N_STATES][N_STATES]) {
    for (int i = 0; i < N_STATES; i++) {
      for (int j = 0; j < N_STATES; j++) {
        P_out[i][j] = P[i * N_STATES + j];
      }
    }
  }

private:
  // Apply parameter constraints (inline for efficiency)
  void constrainParameters(casadi_real* x_state) {
    // x[0] = theta - no constraint
    // x[1] = omega - no constraint
    // x[2] = i - no constraint

    // x[3] = R (resistance)
    if (x_state[3] < R_min) x_state[3] = R_min;
    if (x_state[3] > R_max) x_state[3] = R_max;

    // x[4] = L (inductance)
    if (x_state[4] < L_min) x_state[4] = L_min;
    if (x_state[4] > L_max) x_state[4] = L_max;

    // x[5] = Ke (back-EMF constant)
    if (x_state[5] < Ke_min) x_state[5] = Ke_min;
    if (x_state[5] > Ke_max) x_state[5] = Ke_max;

    // x[6] = Kt (torque constant)
    if (x_state[6] < Kt_min) x_state[6] = Kt_min;
    if (x_state[6] > Kt_max) x_state[6] = Kt_max;
  }
};

#endif // EKF_WRAPPER_H
