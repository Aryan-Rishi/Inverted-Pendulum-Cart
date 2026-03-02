#include <pendulum_system_calculations.h>

class KalmanFilter {
  public:
  KalmanFilter(double timestep);
  ~KalmanFilter();

  void update();
  void predict();

  private:
  casadi_real* state;
  casadi_real* input;
  casadi_real* output;
  const double timestep;
};