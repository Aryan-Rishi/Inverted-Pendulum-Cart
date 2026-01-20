import numpy as np
import scipy.optimize

class MPCController:
    def __init__(self):
        # MPC Parameters
        self.horizon = 100 # High frequency horizon (N=100 * 0.002s = 0.2s)
                           # Limited by solving speed of scipy.minimize (minimise)
        
        # System Model (A, B) - Will be patched by Solver
        # Default: Identity/Zero (No control until patched)
        self.A = np.array([
            [0.0000, 1.0000, 0.0000, 0.0000],
            [0.0000, 0.0000, -0.4905, 0.0000],
            [0.0000, 0.0000, 0.0000, 1.0000],
            [0.0000, 0.0000, 14.7150, 0.0000]
        ])
        self.B = np.array([
            [0.0000],
            [1.0000],
            [0.0000],
            [-1.4286]
        ])
        
        # Cost Weights
        self.Q = np.eye(4) # State Penalty
        self.R = np.eye(1) * 0.1      # Control Penalty
        
        # Terminal Cost (P) - Calculated via LQR (CARE)
        # Critical for stability in short horizons
        self.P = np.array([
            [2.2917, 2.1261, 8.2473, 2.1882],
            [2.1261, 4.0317, 16.7124, 4.4264],
            [8.2473, 16.7124, 128.5868, 33.5087],
            [2.1882, 4.4264, 33.5087, 8.8716]
        ])
        
        # Warm start
        self.u_guess = np.zeros(self.horizon)

    def update(self, x, dt):
        # Receding Horizon Control using "Scipy Optimize"
        # Real-time control: Uses small steps (dt ~ 0.002) for high precision in real time system.
        
        N = self.horizon
        x0 = np.array(x)
        
        # Resize guess if horizon changed (sanity check)
        if len(self.u_guess) != N:
            self.u_guess = np.zeros(N)
        
        def cost_fn(u_seq):
            cost = 0.0
            x_curr = x0.copy()
            
            # Vectorised prediction could be faster, but loop is clearer for Euler
            for k in range(N):
                u_k = u_seq[k]
                
                # Step cost: x'Qx + u'Ru
                cost += x_curr.T @ self.Q @ x_curr + (u_k**2) * self.R[0,0]
                
                # Euler Integration: x_new = x + (Ax + Bu) * dt
                x_dot = self.A @ x_curr + (self.B @ np.array([u_k])).flatten()
                x_curr = x_curr + x_dot * dt
                
            # Terminal Cost: x_N' P x_N
            cost += x_curr.T @ self.P @ x_curr
            return cost
            
        # Optimisation
        # Warm Start: Shift previous solution
        self.u_guess = np.roll(self.u_guess, -1)
        self.u_guess[-1] = 0.0 # New input guess
        
        # Limit max iterations for speed (Real-Time constraint approximation)
        res = scipy.optimize.minimize(cost_fn, self.u_guess, method='SLSQP', options={'disp': False, 'ftol': 1e-3, 'maxiter': 20})
        
        if res.success:
            self.u_guess = res.x
        else:
            # Fallback update for guess
             self.u_guess = res.x
            
        u_opt = res.x[0]
        return float(u_opt)