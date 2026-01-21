import numpy as np
import scipy.signal

class PolePlacementController:
    def __init__(self):
        # Desired Poles
        self.poles = [-1.0, -1.0, -1.0, -1.0]
        self.K = np.array([[-0.4657, -1.3782, -24.7795, -6.5860]])

    def update(self, x, dt):
        if self.K is None:
            self.K = np.array([[-0.4657, -1.3782, -24.7795, -6.5860]])
            
        x_vec = np.array(x).reshape(-1, 1)
        u = -self.K @ x_vec
        return float(u[0, 0])