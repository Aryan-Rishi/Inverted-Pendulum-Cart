"""
Two-stage motor parameter estimation.

Stage 1: Estimate electrical parameters (R, L, Ke) - fast dynamics
Stage 2: Estimate mechanical parameters (Kt) using fixed electrical params - slow dynamics

This improves convergence by separating timescales and reducing coupling.
"""

import numpy as np
import casadi as ca
from typing import Tuple, Dict


class TwoStageMotorEstimator:
    """
    Two-stage Extended Kalman Filter for motor parameter estimation.

    Stage 1 (Electrical): Estimates R, L, Ke with state [theta, omega, i, R, L, Ke]
    Stage 2 (Mechanical): Estimates Kt with state [theta, omega, i, Kt] (R, L, Ke fixed)
    """

    def __init__(self,
                 rotor_inertia: float = 1e-4,
                 damping: float = 1e-5,
                 motor_gearbox: float = 1,
                 motor_current_limit: float = 1.0,
                 ts: float = 0.01,
                 stage1_duration: int = 500):
        """
        Initialize two-stage estimator.

        Args:
            rotor_inertia: Rotor inertia J (kg·m²)
            damping: Viscous damping b (N·m·s)
            motor_gearbox: Gearbox ratio G
            motor_current_limit: Current saturation limit (A)
            ts: Sample time (s)
            stage1_duration: Number of steps to run stage 1 before switching
        """
        self.J = rotor_inertia
        self.b = damping
        self.G = motor_gearbox
        self.i_limit = motor_current_limit
        self.Ts = ts
        self.stage1_duration = stage1_duration

        self.step_count = 0
        self.stage = 1  # Start in stage 1

        # Stage 1 state: [theta, omega, i, R, L, Ke]
        self.n_states_s1 = 6
        self.x_est_s1 = np.zeros(self.n_states_s1)
        self.P_s1 = np.eye(self.n_states_s1) * 0.1

        # Stage 2 state: [theta, omega, i, Kt]
        self.n_states_s2 = 4
        self.x_est_s2 = np.zeros(self.n_states_s2)
        self.P_s2 = np.eye(self.n_states_s2) * 0.1

        # Fixed parameters (set after stage 1)
        self.R_fixed = None
        self.L_fixed = None
        self.Ke_fixed = None

        # Measurement dimension: [theta, i]
        self.n_measurements = 2
        self.n_inputs = 2

        # Build CasADi functions
        self._build_stage1_functions()
        self._build_stage2_functions()

    def _build_stage1_functions(self):
        """Build stage 1 (electrical) EKF functions."""
        x = ca.SX.sym('x', self.n_states_s1)
        u = ca.SX.sym('u', self.n_inputs)

        # Extract states
        theta = x[0]
        omega = x[1]
        i = x[2]
        R = x[3]
        L = x[4]
        Ke = x[5]

        # Extract inputs
        V = u[0]
        T_load = u[1]

        # Use a nominal Kt for stage 1 (will estimate in stage 2)
        Kt_nominal = 0.4

        # Dynamics
        dtheta_dt = omega
        domega_dt = (Kt_nominal * self.G * i - self.b * omega - T_load) / self.J
        di_dt = (V - Ke * self.G * omega - R * i) / L
        dR_dt = 0
        dL_dt = 0
        dKe_dt = 0

        f_cont = ca.vertcat(dtheta_dt, domega_dt, di_dt, dR_dt, dL_dt, dKe_dt)
        x_next = x + f_cont * self.Ts

        F = ca.jacobian(x_next, x)
        h = ca.vertcat(theta, i)
        H = ca.jacobian(h, x)

        self.f_s1 = ca.Function('f_s1', [x, u], [x_next])
        self.F_s1 = ca.Function('F_s1', [x, u], [F])
        self.h_s1 = ca.Function('h_s1', [x], [h])
        self.H_s1 = ca.Function('H_s1', [x], [H])

    def _build_stage2_functions(self):
        """Build stage 2 (mechanical) EKF functions."""
        x = ca.SX.sym('x', self.n_states_s2)
        u = ca.SX.sym('u', self.n_inputs)
        params = ca.SX.sym('params', 3)  # [R, L, Ke]

        # Extract states
        theta = x[0]
        omega = x[1]
        i = x[2]
        Kt = x[3]

        # Extract inputs
        V = u[0]
        T_load = u[1]

        # Extract fixed parameters
        R = params[0]
        L = params[1]
        Ke = params[2]

        # Dynamics
        dtheta_dt = omega
        domega_dt = (Kt * self.G * i - self.b * omega - T_load) / self.J
        di_dt = (V - Ke * self.G * omega - R * i) / L
        dKt_dt = 0

        f_cont = ca.vertcat(dtheta_dt, domega_dt, di_dt, dKt_dt)
        x_next = x + f_cont * self.Ts

        F = ca.jacobian(x_next, x)
        h = ca.vertcat(theta, i)
        H = ca.jacobian(h, x)

        self.f_s2 = ca.Function('f_s2', [x, u, params], [x_next])
        self.F_s2 = ca.Function('F_s2', [x, u, params], [F])
        self.h_s2 = ca.Function('h_s2', [x], [h])
        self.H_s2 = ca.Function('H_s2', [x], [H])

    def initialize(self, initial_params: Dict[str, float], P0_scale: float = 0.1):
        """
        Initialize both stages.

        Args:
            initial_params: Dict with initial guesses for R, L, Ke, Kt
            P0_scale: Scale factor for initial covariance
        """
        # Stage 1 initialization
        self.x_est_s1 = np.array([
            0.0,  # theta
            0.0,  # omega
            0.0,  # i
            initial_params.get('R', 4.0),
            initial_params.get('L', 2e-3),
            initial_params.get('Ke', 0.35)
        ])

        self.P_s1 = np.diag([
            0.01,    # theta
            0.1,     # omega
            0.1,     # i
            0.1,     # R
            1e-7,    # L
            0.001    # Ke
        ]) * P0_scale

        # Stage 2 initialization
        self.x_est_s2 = np.array([
            0.0,  # theta
            0.0,  # omega
            0.0,  # i
            initial_params.get('Kt', 0.38)
        ])

        self.P_s2 = np.diag([
            0.01,   # theta
            0.1,    # omega
            0.1,    # i
            0.001   # Kt
        ]) * P0_scale

        self.step_count = 0
        self.stage = 1

    def step(self, u: np.ndarray, z: np.ndarray,
             Q_s1: np.ndarray = None, Q_s2: np.ndarray = None,
             R: np.ndarray = None) -> Dict:
        """
        Perform one EKF step (automatically switches between stages).

        Args:
            u: Input [V, T_load]
            z: Measurement [theta, i]
            Q_s1: Stage 1 process noise (optional)
            Q_s2: Stage 2 process noise (optional)
            R: Measurement noise (optional)

        Returns:
            Dictionary with state and parameter estimates
        """
        # Default noise matrices
        if Q_s1 is None:
            Q_s1 = np.diag([1e-4, 1e-2, 1e-2, 1e-7, 1e-9, 1e-8])

        if Q_s2 is None:
            Q_s2 = np.diag([1e-4, 1e-2, 1e-2, 1e-8])

        if R is None:
            R = np.diag([0.01**2, 0.05**2])

        self.step_count += 1

        # Check if we should switch to stage 2
        if self.stage == 1 and self.step_count >= self.stage1_duration:
            self._switch_to_stage2()

        # Run appropriate stage
        if self.stage == 1:
            return self._step_stage1(u, z, Q_s1, R)
        else:
            return self._step_stage2(u, z, Q_s2, R)

    def _step_stage1(self, u, z, Q, R):
        """Stage 1 step (electrical parameters)."""
        # Predict
        x_pred = np.array(self.f_s1(self.x_est_s1, u)).flatten()
        x_pred[2] = np.clip(x_pred[2], -self.i_limit, self.i_limit)

        F = np.array(self.F_s1(self.x_est_s1, u))
        P_pred = F @ self.P_s1 @ F.T + Q

        # Update
        H = np.array(self.H_s1(x_pred))
        z_pred = np.array(self.h_s1(x_pred)).flatten()
        innovation = z - z_pred
        S = H @ P_pred @ H.T + R
        K = P_pred @ H.T @ np.linalg.inv(S)

        self.x_est_s1 = x_pred + K @ innovation

        # Constrain parameters
        self.x_est_s1[3] = np.clip(self.x_est_s1[3], 0.1, 100.0)   # R
        self.x_est_s1[4] = np.clip(self.x_est_s1[4], 1e-6, 1.0)    # L
        self.x_est_s1[5] = np.clip(self.x_est_s1[5], 0.01, 10.0)   # Ke

        self.P_s1 = (np.eye(self.n_states_s1) - K @ H) @ P_pred

        return {
            'stage': 1,
            'x_est': self.x_est_s1.copy(),
            'parameters': {
                'R': self.x_est_s1[3],
                'L': self.x_est_s1[4],
                'Ke': self.x_est_s1[5],
                'Kt': 0.4  # Nominal
            },
            'innovation': innovation
        }

    def _step_stage2(self, u, z, Q, R):
        """Stage 2 step (mechanical parameters)."""
        params = np.array([self.R_fixed, self.L_fixed, self.Ke_fixed])

        # Predict
        x_pred = np.array(self.f_s2(self.x_est_s2, u, params)).flatten()
        x_pred[2] = np.clip(x_pred[2], -self.i_limit, self.i_limit)

        F = np.array(self.F_s2(self.x_est_s2, u, params))
        P_pred = F @ self.P_s2 @ F.T + Q

        # Update
        H = np.array(self.H_s2(x_pred))
        z_pred = np.array(self.h_s2(x_pred)).flatten()
        innovation = z - z_pred
        S = H @ P_pred @ H.T + R
        K = P_pred @ H.T @ np.linalg.inv(S)

        self.x_est_s2 = x_pred + K @ innovation

        # Constrain Kt
        self.x_est_s2[3] = np.clip(self.x_est_s2[3], 0.01, 10.0)

        self.P_s2 = (np.eye(self.n_states_s2) - K @ H) @ P_pred

        return {
            'stage': 2,
            'x_est': self.x_est_s2.copy(),
            'parameters': {
                'R': self.R_fixed,
                'L': self.L_fixed,
                'Ke': self.Ke_fixed,
                'Kt': self.x_est_s2[3]
            },
            'innovation': innovation
        }

    def _switch_to_stage2(self):
        """Switch from stage 1 to stage 2."""
        print(f"\n*** Switching to Stage 2 (mechanical) at step {self.step_count} ***")
        print(f"Fixed electrical parameters:")
        print(f"  R  = {self.x_est_s1[3]:.4f} Ω")
        print(f"  L  = {self.x_est_s1[4]*1e6:.2f} μH")
        print(f"  Ke = {self.x_est_s1[5]:.4f} V·s/rad")

        # Fix electrical parameters
        self.R_fixed = self.x_est_s1[3]
        self.L_fixed = self.x_est_s1[4]
        self.Ke_fixed = self.x_est_s1[5]

        # Transfer dynamic states to stage 2
        self.x_est_s2[0:3] = self.x_est_s1[0:3]

        self.stage = 2

    def get_parameter_estimates(self) -> Dict[str, float]:
        """Get current parameter estimates."""
        if self.stage == 1:
            return {
                'R': self.x_est_s1[3],
                'L': self.x_est_s1[4],
                'Ke': self.x_est_s1[5],
                'Kt': 0.4  # Nominal
            }
        else:
            return {
                'R': self.R_fixed,
                'L': self.L_fixed,
                'Ke': self.Ke_fixed,
                'Kt': self.x_est_s2[3]
            }
