#include "kalman.h"
#include <stdlib.h>

KalmanFilter::KalmanFilter(double timestep) : timestep(timestep) {
  state = (casadi_real*)calloc(sizeof(casadi_real), pend_system_sparsity_in(0)[0]);
  input = (casadi_real*)calloc(sizeof(casadi_real), pend_system_sparsity_in(0)[1]);
  output = (casadi_real*)calloc(sizeof(casadi_real), pend_system_sparsity_out(0)[0]);
}
KalmanFilter::~KalmanFilter() {
  free(state), state = NULL;
  free(input), input = NULL;
  free(output), output = NULL;
}