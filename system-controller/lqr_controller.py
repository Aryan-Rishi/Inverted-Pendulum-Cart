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
        return float(u[0, 0])