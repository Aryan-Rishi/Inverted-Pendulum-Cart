#include "kalman.h"
#include <string.h>

KalmanFilter::KalmanFilter(double timestep) : timestep(timestep) {
  // Initialise matrices to zero
  memset(Q, 0, sizeof(Q));
  memset(R_noise, 0, sizeof(R_noise));
  memset(K_lqr, 0, sizeof(K_lqr));
  memset(K_lqi, 0, sizeof(K_lqi));
  memset(x_est, 0, sizeof(x_est));
  memset(P_est, 0, sizeof(P_est));

  // Basic Identity for initial P
  for (int i = 0; i < 6; i++) {
    P_est[i * 6 + i] = 1.0;
    Q[i * 6 + i] = 0.01;
  }

  // TUNED PROCESS NOISE (Q): Velocity channels are unmeasured. The physical 
  // Euler integration is an approximation. We heavily inflate process noise 
  // to force the Kalman filter to derive velocities from the precise encoders 
  // instead of blindly trusting its gravity model simulation.
  Q[1 * 6 + 1] = 10.0;   // x_dot noise
  Q[2 * 6 + 2] = 1;      // theta noise
  Q[3 * 6 + 3] = 100.0;  // theta_dot noise

  // TUNED MEASUREMENT NOISE (R): rotary encoders are exceptionally precise.
  R_noise[0] = 0.001;  // X variance     (R[0][0])
  R_noise[3] = 0.0001; // Theta variance (R[1][1])

  // Pre-allocate CasADi workspace buffers ONCE to prevent heap fragmentation
  casadi_int sz_arg, sz_res, sz_iw, sz_w;
  casadi_int max_sz_iw = 0, max_sz_w = 0;

  ekf_predict_work(&sz_arg, &sz_res, &sz_iw, &sz_w);
  if(sz_iw > max_sz_iw) max_sz_iw = sz_iw;
  if(sz_w > max_sz_w) max_sz_w = sz_w;

  ekf_update_work(&sz_arg, &sz_res, &sz_iw, &sz_w);
  if(sz_iw > max_sz_iw) max_sz_iw = sz_iw;
  if(sz_w > max_sz_w) max_sz_w = sz_w;

  lqr_update_work(&sz_arg, &sz_res, &sz_iw, &sz_w);
  if(sz_iw > max_sz_iw) max_sz_iw = sz_iw;
  if(sz_w > max_sz_w) max_sz_w = sz_w;

  lqi_update_work(&sz_arg, &sz_res, &sz_iw, &sz_w);
  if(sz_iw > max_sz_iw) max_sz_iw = sz_iw;
  if(sz_w > max_sz_w) max_sz_w = sz_w;

  iw_work = max_sz_iw > 0 ? new casadi_int[max_sz_iw] : nullptr;
  w_work = max_sz_w > 0 ? new casadi_real[max_sz_w] : nullptr;
}

KalmanFilter::~KalmanFilter() {
  if (iw_work) delete[] iw_work;
  if (w_work) delete[] w_work;
}

void KalmanFilter::predict(const casadi_real u[2]) {
  // ekf_predict arguments: [x, u, P, Q, Ts]
  // outputs: [x_pred, P_pred]

  casadi_real ts_array[1] = {timestep};

  // Copy current state to prediction so we can pass it in
  // Note: If CasADi takes inputs and writes outputs directly, we need separate
  // buffers.
  casadi_real x_in[6];
  casadi_real P_in[36];
  memcpy(x_in, x_est, sizeof(x_est));
  memcpy(P_in, P_est, sizeof(P_est));

  arg_predict[0] = x_in;
  arg_predict[1] = (casadi_real *)u;
  arg_predict[2] = P_in;
  arg_predict[3] = Q;
  arg_predict[4] = ts_array;

  res_predict[0] = x_est; // Write prediction directly to state
  res_predict[1] = P_est; // Write P prediction directly

  ekf_predict(arg_predict, res_predict, iw_work, w_work, 0);
}

void KalmanFilter::update(const casadi_real z[2]) {
  // ekf_update arguments: [x_pred, P_pred, z, R]
  // outputs: [x_est, P_est, innovation, K]

  casadi_real x_pred[6];
  casadi_real P_pred[36];
  memcpy(x_pred, x_est, sizeof(x_est));
  memcpy(P_pred, P_est, sizeof(P_est));

  arg_update[0] = x_pred;
  arg_update[1] = P_pred;
  arg_update[2] = (casadi_real *)z;
  arg_update[3] = R_noise;

  res_update[0] = x_est;
  res_update[1] = P_est;
  res_update[2] = innovation;
  res_update[3] = K_kf;

  ekf_update(arg_update, res_update, iw_work, w_work, 0);
}

void KalmanFilter::calculate_lqi(casadi_real target_pos, const casadi_real integral[2], casadi_real u_out[2]) {
  // lqi_update args: [x_aug (8), K (2x8), target] -> [u]
  // Augmented state: [x_est (6), integral_x, integral_theta]
  casadi_real x_aug[8];
  memcpy(x_aug, x_est, sizeof(x_est));
  x_aug[6] = integral[0];
  x_aug[7] = integral[1];

  casadi_real target_array[1] = {target_pos};

  // Convert row-major K_lqi (2x8) to column-major for CasADi
  casadi_real K_col_major[16];
  for (int row = 0; row < 2; row++) {
    for (int col = 0; col < 8; col++) {
      K_col_major[col * 2 + row] = K_lqi[row * 8 + col];
    }
  }

  arg_lqi[0] = x_aug;
  arg_lqi[1] = K_col_major;
  arg_lqi[2] = target_array;

  res_lqi[0] = u_out;

  lqi_update(arg_lqi, res_lqi, iw_work, w_work, 0);
}

void KalmanFilter::calculate_lqr(casadi_real target_pos, casadi_real u_out[2]) {
  // lqr_update args: [x, K, target] -> [u]
  casadi_real target_array[1] = {target_pos};

  // Convert row-major K_lqr from Python/Numpy to column-major for CasADi (2x6 matrix)
  // CRITICAL: CasADi C++ natively reads arg[1][0], arg[1][2], arg[1][4]... to calculate u1.
  // If passed directly as row-major, the spatial matrix gets scrambled against the state vector!
  casadi_real K_col_major[12];
  for (int row = 0; row < 2; row++) {
    for (int col = 0; col < 6; col++) {
      K_col_major[col * 2 + row] = K_lqr[row * 6 + col];
    }
  }

  arg_lqr[0] = x_est;
  arg_lqr[1] = K_col_major;
  arg_lqr[2] = target_array;

  res_lqr[0] = u_out;

  lqr_update(arg_lqr, res_lqr, iw_work, w_work, 0);
}