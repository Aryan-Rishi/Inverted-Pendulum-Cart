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
  R_noise[0] = 0.01; // Theta
  R_noise[3] = 0.01;