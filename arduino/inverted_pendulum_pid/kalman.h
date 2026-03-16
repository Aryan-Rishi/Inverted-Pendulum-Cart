#ifndef KALMAN_H
#define KALMAN_H

#include "pendulum_ekf_lqr.h"
#include <Arduino.h>

// Note: Ensure the CasADi functions generated output arrays correctly.
// n_states = 6
// n_meas = 2
// n_inputs = 2

class KalmanFilter {
public:
  KalmanFilter(double timestep);
  ~KalmanFilter();

  // Configuration / Tuning parameters
  casadi_real Q[36];      // 6x6 Flattened
  casadi_real R_noise[4]; // 2x2 Flattened
  casadi_real K_lqr[12];  // 2x6 Flattened
  casadi_real K_lqi[16];  // 2x8 Flattened (LQR with integral action on x and theta)

  // Core state
  casadi_real x_est[6];
  casadi_real P_est[36];

  // Predict Step (EKF)
  void predict(const casadi_real u[2]);

  // Update Step (EKF)
  void update(const casadi_real z[2]);

  // Calculate LQR Control
  void calculate_lqr(casadi_real target_pos, casadi_real u_out[2]);

  // Calculate LQI Control (augmented state with integral of x and theta)
  void calculate_lqi(casadi_real target_pos, const casadi_real integral[2], casadi_real u_out[2]);

  double get_timestep() const { return timestep; }

private:
  const double timestep;

  // Temporary buffers for CasADi functions
  const casadi_real *arg_predict[5];
  casadi_real *res_predict[2];

  const casadi_real *arg_update[4];
  casadi_real *res_update[4];
  casadi_real innovation[2]; // size of z
  casadi_real K_kf[12]; // 6x2

  const casadi_real *arg_lqr[3];
  casadi_real *res_lqr[1];

  const casadi_real *arg_lqi[3];
  casadi_real *res_lqi[1];
  
  // Workspace buffers to eliminate heap fragmentation
  casadi_int *iw_work;
  casadi_real *w_work;
};

#endif // KALMAN_H