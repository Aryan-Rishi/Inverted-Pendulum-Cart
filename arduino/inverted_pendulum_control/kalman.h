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
