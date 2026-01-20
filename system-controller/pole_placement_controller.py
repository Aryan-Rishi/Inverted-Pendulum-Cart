import numpy as np

class PolePlacementController:
    def __init__(self):
        # Placeholder K - Will be patched by calc_poles.py
        self.K = np.array([[-1.5165, -2.8290, -30.7590, -8.0003]])

    def update(self, x, dt):
        """
        State Feedback Control Law: u = -Kx
        x: State vector [position, velocity, angle, angular_velocity]
        """
        # Ensure x is a numpy array
        x_vec = np.array(x).reshape(4, 1)
        
        # Determine u
        # Logic: We want to stabilise to 0.
        # u = -K @ x
        u = -self.K @ x_vec
        
        return float(u[0, 0])