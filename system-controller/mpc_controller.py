import numpy as np
import scipy.optimize
import scipy.linalg

class MPCController:
    def __init__(self):
        # MPC Parameters
        self.horizon = 20 # Reduced vars, robust
        self.dt_pred = 0.05 # 1.0s horizon
        self.max_force = 10.0
        
        # System Model (A, B)
        self.A = np.array([
            [0.0000, 1.0000, 0.0000, 0.0000],
            [0.0000, 0.0000, -0.4905, 0.0071],
            [0.0000, 0.0000, 0.0000, 1.0000],
            [0.0000, 0.0000, 14.7150, -0.2143]
        ])
        self.B = np.array([
            [0.0000],
            [1.0000],
            [0.0000],
            [-1.4286]
        ])
        
        # Cost Weights
        # High penalty on Angle (2) and Position (0)
        self.Q = np.diag([1.0, 0.1, 10.0, 0.1]) 
        self.R = np.eye(1) * 0.1      # Stronger control penalty to prevent saturation
        
        # Terminal Cost (P) - Calculated Dynamically
        # Solves Continuous ARE: A'P + PA - PBR^-1B'P + Q = 0
        self.P = scipy.linalg.solve_continuous_are(self.A, self.B, self.Q, self.R)
        
        # Warm start
        self.u_guess = np.zeros(self.horizon)

    def update(self, x, dt):
        # Receding Horizon Control using Scipy Optimise
        dt = self.dt_pred # Use coarse step for prediction
        
        N = self.horizon
        x0 = np.array(x)
        
        # Resize guess if horizon changed
        if len(self.u_guess) != N:
            self.u_guess = np.zeros(N)
        
        def cost_fn(u_seq):
            cost = 0.0
            x_curr = x0.copy()
            
            for k in range(N):
                u_k = u_seq[k]
                
                # Step cost
                cost += x_curr.T @ self.Q @ x_curr + (u_k**2) * self.R[0,0]
                
                # Euler Integration
                x_dot = self.A @ x_curr + (self.B @ np.array([u_k])).flatten()
                x_curr = x_curr + x_dot * dt
                
            # Terminal Cost
            cost += x_curr.T @ self.P @ x_curr
            return cost
            
        # Optimization
        # Warm Start
        self.u_guess = np.roll(self.u_guess, -1)
        self.u_guess[-1] = 0.0
        
        # Bounds for force
        bounds = [(-self.max_force, self.max_force) for _ in range(N)]
        
        # Limit max iterations 
        res = scipy.optimize.minimize(cost_fn, self.u_guess, method='SLSQP', bounds=bounds, options={'disp': False, 'ftol': 1e-3, 'maxiter': 50})
        
        if res.success:
            self.u_guess = res.x
        else:
             self.u_guess = res.x
            
        u_opt = res.x[0]
        return float(u_opt)