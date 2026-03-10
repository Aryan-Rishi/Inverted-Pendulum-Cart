#include "kalman.h"
#include <string.h>

KalmanFilter::KalmanFilter(double timestep) : timestep(timestep) {
  // Initialise matrices to zero
  memset(Q, 0, sizeof(Q));
  memset(R_noise, 0, sizeof(R_noise));
  memset(K_lqr, 0, sizeof(K_lqr));
  memset(x_est, 0, sizeof(x_est));
  memset(P_est, 0, sizeof(P_est));

  // Basic Identity for initial P
  for (int i = 0; i < 6; i++) {
    P_est[i * 6 + i] = 1.0;
    Q[i * 6 + i] = 0.01;
  }
  R_noise[0] = 0.01;  // X variance
  R_noise[5] = 0.01;  // Theta variance
  R_noise[10] = 0.01; // I1 variance
  R_noise[15] = 0.01; // I2 variance
}

KalmanFilter::~KalmanFilter() {
  // Nothing allocated dynamically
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

  // Requires iw and w arguments, but they are sizes 0 for our function usually.
  // Check sizes just in case:
  // ekf_predict_work(casadi_int *sz_arg, casadi_int* sz_res, casadi_int *sz_iw,
  // casadi_int *sz_w) We assume 0 for iw and w as they are simple functions
  // normally.
  casadi_int sz_arg, sz_res, sz_iw, sz_w;
  ekf_predict_work(&sz_arg, &sz_res, &sz_iw, &sz_w);

  // Allocate work memory if > 0
  casadi_int *iw = sz_iw > 0 ? new casadi_int[sz_iw] : nullptr;
  casadi_real *w = sz_w > 0 ? new casadi_real[sz_w] : nullptr;

  ekf_predict(arg_predict, res_predict, iw, w, 0);

  if (iw)
    delete[] iw;
  if (w)
    delete[] w;
}

void KalmanFilter::update(const casadi_real z[4]) {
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

  casadi_int sz_arg, sz_res, sz_iw, sz_w;
  ekf_update_work(&sz_arg, &sz_res, &sz_iw, &sz_w);

  casadi_int *iw = sz_iw > 0 ? new casadi_int[sz_iw] : nullptr;
  casadi_real *w = sz_w > 0 ? new casadi_real[sz_w] : nullptr;

  ekf_update(arg_update, res_update, iw, w, 0);

  if (iw)
    delete[] iw;
  if (w)
    delete[] w;
}

void KalmanFilter::calculate_lqr(casadi_real target_pos, casadi_real u_out[2]) {
  // lqr_update args: [x, K, target] -> [u]
  casadi_real target_array[1] = {target_pos};

  arg_lqr[0] = x_est;
  arg_lqr[1] = K_lqr;
  arg_lqr[2] = target_array;

  res_lqr[0] = u_out;

  casadi_int sz_arg, sz_res, sz_iw, sz_w;
  lqr_update_work(&sz_arg, &sz_res, &sz_iw, &sz_w);

  casadi_int *iw = sz_iw > 0 ? new casadi_int[sz_iw] : nullptr;
  casadi_real *w = sz_w > 0 ? new casadi_real[sz_w] : nullptr;

  lqr_update(arg_lqr, res_lqr, iw, w, 0);

  if (iw)
    delete[] iw;
  if (w)
    delete[] w;
}