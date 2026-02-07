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