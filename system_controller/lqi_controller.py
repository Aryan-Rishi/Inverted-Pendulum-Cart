import numpy as np
import scipy.linalg

def calc_lqi(A : np.ndarray, B : np.ndarray, Q : np.ndarray | None = None, R : np.ndarray | None = None) -> np.ndarray:
  """LQR with integral action on x (position error) and theta (angle error).
  Augments state with [∫x, ∫theta] and solves CARE on the augmented system."""
  n = A.shape[0]
  n_int = 2  # integrate x (index 0) and theta (index 2)

  C_i = np.zeros((n_int, n))
  C_i[0, 0] = 1  # x
  C_i[1, 2] = 1  # theta

  A_aug = np.block([[A,   np.zeros((n,     n_int))],
                    [C_i, np.zeros((n_int, n_int))]])
  B_aug = np.block([[B],
                    [np.zeros((n_int, B.shape[1]))]])

  if Q is None:
    Q = np.eye(n + n_int)
  if R is None:
    R = np.eye(B.shape[1])

  P = scipy.linalg.solve_continuous_are(A_aug, B_aug, Q, R)
  K_gain = np.linalg.inv(R) @ B_aug.T @ P
  return K_gain


class LQIController:
  """LQR with integral action. Accumulates integral of x and theta from
  the estimated state, then feeds the augmented state [x_est; ∫x; ∫theta]
  to the gain matrix."""

  def __init__(self, integrate_below_deadband_only: bool = False, deadband_voltage: float = 0.25,
               angle_gate_rad: float | None = None,
               integral_limit: list[float] | None = None):
    self.K = None
    self._integral = np.zeros(2)
    self.integrate_below_deadband_only = integrate_below_deadband_only
    self.deadband_voltage = deadband_voltage
    self.angle_gate_rad = angle_gate_rad  # if set, ∫x only accumulates when |theta| < this
    self._integral_limit = np.array(integral_limit if integral_limit is not None else [5.0, 2.0])
    self._u_prev = np.zeros(1)  # last applied u, used for deadband check

  def reset(self):
    self._integral[:] = 0.0
    self._u_prev[:] = 0.0

  def update(self, x, dt, target_position: float = 0.0):
    x_vec = np.array(x).flatten()

    if self.integrate_below_deadband_only:
      # Match Arduino: check previously applied u, integrate if ANY output is below deadband
      should_integrate = np.any(np.abs(self._u_prev) < self.deadband_voltage)
    else:
      should_integrate = True

    # Gate ∫x on pendulum angle: don't accumulate position error while actively correcting angle.
    # This decouples the two objectives — position correction only runs when the pendulum is
    # near vertical, allowing a higher ∫x weight without limit cycling during angle transients.
    integrate_x = should_integrate and (
      self.angle_gate_rad is None or abs(x_vec[2]) < self.angle_gate_rad
    )
    if integrate_x:
      self._integral[0] += (x_vec[0] - target_position) * dt  # ∫(x - x_target)
    if should_integrate:
      self._integral[1] += x_vec[2] * dt                       # ∫theta
    np.clip(self._integral, -self._integral_limit, self._integral_limit, out=self._integral)

    x_aug = np.concatenate([x_vec, self._integral]).reshape(-1, 1)
    u = -self.K @ x_aug
    self._u_prev = u.flatten()

    if u.shape[0] == 1:
      return float(u[0, 0])
    else:
      return u.flatten()