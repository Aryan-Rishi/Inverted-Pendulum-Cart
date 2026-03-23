#ifndef SIMPLE_ESTIMATOR_H
#define SIMPLE_ESTIMATOR_H

#include "pendulum_ekf_lqr.h"
#include <Arduino.h>

// ============================================================
//  EMA SMOOTHING FACTORS — tune these at the lab bench
//  α closer to 1.0 = less smoothing (faster response, more noise)
//  α closer to 0.0 = more smoothing (slower response, less noise)
// ============================================================
#define ALPHA_X_DOT     0.8   // EMA alpha for cart velocity
#define ALPHA_THETA_DOT 0.8   // EMA alpha for pendulum angular velocity

/**
 * SimpleEstimator — EKF bypass for raw sensor + EMA-filtered differentiation.
 *
 * Mirrors the KalmanFilter public interface so the .ino control path
 * (LQR/LQI computation, integral accumulation, voltage limiting)
 * works identically regardless of which estimator is active.
 *
 * State vector: [x, x_dot, theta, theta_dot, i1, i2]
 *   - x, theta: raw encoder readings (no filtering)
 *   - x_dot, theta_dot: numerical derivative + EMA low-pass
 *   - i1, i2: set to 0 (no current estimation without EKF)
 */
class SimpleEstimator {
public:
  // ---- Public state (same layout as KalmanFilter) ----
  casadi_real x_est[6];     // estimated state vector
  casadi_real K_lqr[12];    // 2x6 LQR gain matrix (row-major)
  casadi_real K_lqi[16];    // 2x8 LQI gain matrix (row-major)

  SimpleEstimator() {
    memset(x_est, 0, sizeof(x_est));
    memset(K_lqr, 0, sizeof(K_lqr));
    memset(K_lqi, 0, sizeof(K_lqi));
    prev_x     = 0.0;
    prev_theta = 0.0;
    x_dot_filtered     = 0.0;
    theta_dot_filtered = 0.0;
    first_call = true;
  }

  /**
   * Update state estimate from raw encoder measurements.
   *
   * @param z  Measurement vector [x_position, theta_angle]
   * @param dt Actual timestep in seconds (use measured elapsed time)
   */
  void update(const casadi_real z[2], double dt) {
    casadi_real x_raw     = z[0];
    casadi_real theta_raw = z[1];

    if (first_call) {
      // First iteration: no previous sample to differentiate against
      x_dot_filtered     = 0.0;
      theta_dot_filtered = 0.0;
      first_call = false;
    } else if (dt > 1e-9) {
      // Raw numerical derivative
      casadi_real x_dot_raw     = (x_raw - prev_x) / dt;
      casadi_real theta_dot_raw = (theta_raw - prev_theta) / dt;

      // EMA low-pass filter on velocities
      x_dot_filtered     = ALPHA_X_DOT     * x_dot_raw     + (1.0 - ALPHA_X_DOT)     * x_dot_filtered;
      theta_dot_filtered = ALPHA_THETA_DOT * theta_dot_raw + (1.0 - ALPHA_THETA_DOT) * theta_dot_filtered;
    }

    // Store for next iteration
    prev_x     = x_raw;
    prev_theta = theta_raw;

    // Build state vector: [x, x_dot, theta, theta_dot, i1, i2]
    x_est[0] = x_raw;
    x_est[1] = x_dot_filtered;
    x_est[2] = theta_raw;
    x_est[3] = theta_dot_filtered;
    x_est[4] = 0.0;  // Motor current 1 — not estimated without EKF
    x_est[5] = 0.0;  // Motor current 2 — not estimated without EKF
  }

  // ---- LQR / LQI control (delegates to same CasADi functions) ----

  void calculate_lqr(casadi_real target_pos, casadi_real u_out[2]) {
    casadi_real target_array[1] = {target_pos};

    // Convert row-major K_lqr to column-major for CasADi
    casadi_real K_col_major[12];
    for (int row = 0; row < 2; row++)
      for (int col = 0; col < 6; col++)
        K_col_major[col * 2 + row] = K_lqr[row * 6 + col];

    const casadi_real *args[3] = {x_est, K_col_major, target_array};
    casadi_real *res[1] = {u_out};
    lqr_update(args, res, nullptr, nullptr, 0);
  }

  void calculate_lqi(casadi_real target_pos, const casadi_real integral[2], casadi_real u_out[2]) {
    casadi_real x_aug[8];
    memcpy(x_aug, x_est, sizeof(x_est));
    x_aug[6] = integral[0];
    x_aug[7] = integral[1];

    casadi_real target_array[1] = {target_pos};

    // Convert row-major K_lqi to column-major for CasADi
    casadi_real K_col_major[16];
    for (int row = 0; row < 2; row++)
      for (int col = 0; col < 8; col++)
        K_col_major[col * 2 + row] = K_lqi[row * 8 + col];

    const casadi_real *args[3] = {x_aug, K_col_major, target_array};
    casadi_real *res[1] = {u_out};
    lqi_update(args, res, nullptr, nullptr, 0);
  }

private:
  casadi_real prev_x;
  casadi_real prev_theta;
  casadi_real x_dot_filtered;
  casadi_real theta_dot_filtered;
  bool first_call;
};

#endif // SIMPLE_ESTIMATOR_H
