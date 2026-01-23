import numpy as np

BUFFER_SIZE = 100

class BasicObserver():
  """
  Very basic moving-window based observer for estimating the system state
  """

  def __init__(self, initial_readings : list[float] = [0,0], *args, **kwargs):
    self.x_cache = [0.0] * BUFFER_SIZE
    self.theta_cache = [0.0] * BUFFER_SIZE

    self.x_cache[0] = initial_readings[0]
    self.theta_cache[0] = initial_readings[1]

  def update(self, readings):
    self.x_cache.insert(0,readings[0])
    del self.x_cache[-1]

    self.theta_cache.insert(0,readings[1])
    del self.theta_cache[-1]

  @property
  def state(self):
    return [self.x_cache[0],
            sum(self.x_cache) / BUFFER_SIZE,
            self.theta_cache[0],
            sum(self.theta_cache) / BUFFER_SIZE]
  
class ExtendedKalmanObserver():
  def __init__(self, system, ts, Q : np.ndarray, R : np.ndarray):
    self._state = system.state
    self.system = system
    self.ts = ts

    self.system_size = self.system.state.shape[0]

    # Example covariance initialisation - diag(0.1)
    self.covariance = np.eye(self.system_size)*0.1
    self.Qk = Q
    self.Rk = R

  def reset(self):
    self._state = self.system.state
    self.covariance = np.eye(self.system_size)*0.1
    
  def update(self, measurement : np.ndarray):
    # Update for after controller runs where predict is run
    
    # Update (correct readings)
    measurement_residual = measurement - self.system.H @ self._state # Take only the measurable components of the state
    covariance_residual = self.system.H@self.covariance@self.system.H.T + self.Rk

    kalman_gain = self.covariance@self.system.H.T@np.linalg.inv(covariance_residual)

    self._state = self._state + kalman_gain@measurement_residual
    self.covariance = (np.eye(self.system_size) - kalman_gain@self.system.H)@self.covariance

  def predict(self, u : np.ndarray):
    # Predict next state based on current state and control input
    self._state = self.system.dynamics(self._state, u, self.ts)
    J = self.system.J(self._state, u)
    self.covariance = J@self.covariance@J.T + self.Qk

    
  @property
  def state(self):
    if isinstance(self._state, np.ndarray):
      return self._state.squeeze().tolist()
    return self._state.full().squeeze().tolist() # Convert back from casadi to numpy