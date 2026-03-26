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
        return np.array([float(u[0, 0])]*2)
    
def calc_pole_placement(A : np.ndarray, B : np.ndarray):
    eig_vals = np.linalg.eigvals(A)
    desired = [complex(e.real - 1, e.imag) for e in eig_vals]
    desired = [p if p.real < 0 else -1 for p in desired] # Ensure closed loop stability

    try:
        pp = scipy.signal.place_poles(A,B,desired)
        K = pp.gain_matrix # type: ignore
        return K
    except Exception as e:
        print("Errpr solving pole placement: {e}")