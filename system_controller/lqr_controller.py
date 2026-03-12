import numpy as np
import scipy.linalg

class LQRController:
    def __init__(self):
        # Q matrix (State Penalties) - Size 4x4
        # Diagnals correspond to: {'0': 'position', '1': 'velocity', '2': 'angle', '3': 'angular_velocity'}
        self.Q = np.diag([1.0, 1.0, 1.0, 1.0])
        
        # R matrix (Control Effort Penalty)
        self.R = np.array([[1.0]])
        
        self.K = np.array([[-1.0000, -2.3065, -31.4900, -8.1096]])

    def update(self, x, dt):
        if self.K is None:
            self.K = np.array([[-1.0000, -2.3065, -31.4900, -8.1096]])

        x_vec = np.array(x).reshape(-1, 1)
        u = -self.K @ x_vec
        # Return scalar for single motor, array for multiple motors
        if u.shape[0] == 1:
            return float(u[0, 0])
        else:
            return u.flatten()  # Return [u1, u2, ...] for multiple motors
    
def calc_lqr(A : np.ndarray, B : np.ndarray, Q : np.ndarray | None = None, R : np.ndarray | None = None) -> np.ndarray:
  # Default Q and R (Identity-based)
  if Q is None: Q = np.eye(A.shape[0])
  if R is None: R = np.eye(B.shape[1])

  # Solve LQR (Algebraic Riccati Equation)
  K_matrix = scipy.linalg.solve_continuous_are(A, B, Q, R)
  # Gain K = inv(R) * B.T * P
  P = K_matrix
  K_gain = np.linalg.inv(R) @ B.T @ P
  return K_gain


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

  # Anti-windup limits for [∫x (m·s), ∫theta (rad·s)]
  INTEGRAL_LIMIT = np.array([5.0, 2.0])

  def __init__(self):
    self.K = None
    self._integral = np.zeros(2)

  def reset(self):
    self._integral[:] = 0.0

  def update(self, x, dt):
    x_vec = np.array(x).flatten()

    self._integral[0] += x_vec[0] * dt  # ∫x
    self._integral[1] += x_vec[2] * dt  # ∫theta
    np.clip(self._integral, -self.INTEGRAL_LIMIT, self.INTEGRAL_LIMIT, out=self._integral)

    x_aug = np.concatenate([x_vec, self._integral]).reshape(-1, 1)
    u = -self.K @ x_aug

    if u.shape[0] == 1:
      return float(u[0, 0])
    else:
      return u.flatten()