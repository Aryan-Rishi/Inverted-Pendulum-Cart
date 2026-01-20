import numpy as np
import scipy.linalg

class LQRController:
    def __init__(self):
        # Q matrix (State Penalties) - Size 4x4
        self.Q = np.diag([1.0, 1.0, 100.0, 1.0])
        
        # R matrix (Control Effort Penalty)
        self.R = np.array([[1.0]])
        
        # Manually tuned via GCL linear analysis (Fallback)
        # K = [-3.1623, -6.6059, -62.4765, -14.5875]
        self.K = np.array([[-3.1623, -6.6059, -62.4765, -14.5875]])

    def update(self, x, dt):
        if self.K is None:
             self.K = np.zeros((1, 4))
        
        x_vec = np.array(x).reshape(-1, 1)
        u = -self.K @ x_vec
        return float(u[0, 0])