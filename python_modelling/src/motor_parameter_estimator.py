import numpy as np
import casadi as ca
from typing import Tuple

class MotorParameterEstimator:
    """
    Extended Kalman Filter for estimating motor parameters in real-time.

    Augmented state: x = [theta, omega, i, Kt, Ke, R, L]
    Measurements: z = [theta_measured, i_measured]
    Input: u = [V, T_load]

    The motor parameters (Kt, Ke, R, L) are estimated alongside the dynamic states.
    """

    def __init__(self,
                 rotor_inertia: float = 1e-4,
                 damping: float = 1e-5,
                 motor_gearbox: float = 1,
                 motor_current_limit: float = 1.0,
                 ts: float = 0.01):
        """
        Initialize the motor parameter estimator.

        Args:
            rotor_inertia: Rotor inertia J (kg·m²)
            damping: Viscous damping b (N·m·s)
            motor_gearbox: Gearbox ratio G
            motor_current_limit: Current saturation limit (A)
            ts: Sample time (s)
        """
        self.J = rotor_inertia
        self.b = damping
        self.G = motor_gearbox
        self.i_limit = motor_current_limit
        self.Ts = ts

        # State dimension: [theta, omega, i, Kt, Ke, R, L]
        self.n_states = 7
        # Measurement dimension: [theta, i]
        self.n_measurements = 2
        # Input dimension: [V, T_load]
        self.n_inputs = 2

        # Initialize state estimate and covariance
        self.x_est = np.zeros(self.n_states)
        self.P = np.eye(self.n_states) * 0.1

        # Build CasADi functions for EKF
        self._build_ekf_functions()

    def _build_ekf_functions(self):
        """Build CasADi functions for dynamics, Jacobians, and measurement model."""
        # Symbolic variables
        x = ca.SX.sym('x', self.n_states)
        u = ca.SX.sym('u', self.n_inputs)

        # Extract states
        theta = x[0]
        omega = x[1]
        i = x[2]
        Kt = x[3]
        Ke = x[4]
        R = x[5]
        L = x[6]

        # Extract inputs
        V = u[0]
        T_load = u[1]

        # Dynamics (continuous time)
        dtheta_dt = omega
        domega_dt = (Kt * self.G * i - self.b * omega - T_load) / self.J
        di_dt = (V - Ke * self.G * omega - R * i) / L

        # Parameters are constant (process model)
        dKt_dt = 0
        dKe_dt = 0
        dR_dt = 0
        dL_dt = 0

        f_continuous = ca.vertcat(dtheta_dt, domega_dt, di_dt, dKt_dt, dKe_dt, dR_dt, dL_dt)

        # Discretize using forward Euler (can be improved with RK4 if needed)
        x_next = x + f_continuous * self.Ts

        # State transition Jacobian F = df/dx
        F = ca.jacobian(x_next, x)

        # Measurement model h(x) = [theta, i]
        h = ca.vertcat(theta, i)

        # Measurement Jacobian H = dh/dx
        H = ca.jacobian(h, x)

        # Create CasADi functions
        self.f_func = ca.Function('f', [x, u], [x_next], ['x', 'u'], ['x_next'])
        self.F_func = ca.Function('F', [x, u], [F], ['x', 'u'], ['F'])
        self.h_func = ca.Function('h', [x], [h], ['x'], ['h'])
        self.H_func = ca.Function('H', [x], [H], ['x'], ['H'])

    def predict(self, u: np.ndarray, Q: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """
        EKF prediction step.

        Args:
            u: Input vector [V, T_load]
            Q: Process noise covariance matrix (n_states x n_states)

        Returns:
            x_pred: Predicted state estimate
            P_pred: Predicted error covariance
        """
        # Predict state
        x_pred = np.array(self.f_func(self.x_est, u)).flatten()

        # Apply current limit constraint
        if x_pred[2] > self.i_limit:
            x_pred[2] = self.i_limit
        elif x_pred[2] < -self.i_limit:
            x_pred[2] = -self.i_limit

        # Predict covariance
        F = np.array(self.F_func(self.x_est, u))
        P_pred = F @ self.P @ F.T + Q

        return x_pred, P_pred

    def update(self, x_pred: np.ndarray, P_pred: np.ndarray,
               z: np.ndarray, R: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """
        EKF update step.

        Args:
            x_pred: Predicted state estimate
            P_pred: Predicted error covariance
            z: Measurement vector [theta_measured, i_measured]
            R: Measurement noise covariance matrix (n_measurements x n_measurements)

        Returns:
            x_est: Updated state estimate
            P_est: Updated error covariance
        """
        # Compute measurement Jacobian
        H = np.array(self.H_func(x_pred))

        # Innovation
        z_pred = np.array(self.h_func(x_pred)).flatten()
        innovation = z - z_pred

        # Innovation covariance
        S = H @ P_pred @ H.T + R

        # Kalman gain
        K = P_pred @ H.T @ np.linalg.inv(S)

        # Update state estimate
        x_est = x_pred + K @ innovation

        # Apply parameter constraints (keep parameters positive and reasonable)
        x_est[3] = np.clip(x_est[3], 0.01, 10.0)  # Kt: 0.01 to 10 N·m/A
        x_est[4] = np.clip(x_est[4], 0.01, 10.0)  # Ke: 0.01 to 10 V·s/rad
        x_est[5] = np.clip(x_est[5], 0.1, 100.0)  # R: 0.1 to 100 Ω
        x_est[6] = np.clip(x_est[6], 1e-6, 1.0)   # L: 1 μH to 1 H

        # Update error covariance
        P_est = (np.eye(self.n_states) - K @ H) @ P_pred

        return x_est, P_est

    def step(self, u: np.ndarray, z: np.ndarray,
             Q: np.ndarray, R: np.ndarray) -> dict:
        """
        Perform one complete EKF step (predict + update).

        Args:
            u: Input vector [V, T_load]
            z: Measurement vector [theta_measured, i_measured]
            Q: Process noise covariance
            R: Measurement noise covariance

        Returns:
            Dictionary containing:
                - x_est: Updated state estimate
                - P_est: Updated error covariance
                - innovation: Measurement innovation
                - parameters: Estimated motor parameters {Kt, Ke, R, L}
        """
        # Prediction
        x_pred, P_pred = self.predict(u, Q)

        # Update
        self.x_est, self.P = self.update(x_pred, P_pred, z, R)

        # Compute innovation for diagnostics
        z_pred = np.array(self.h_func(x_pred)).flatten()
        innovation = z - z_pred

        # Extract estimated parameters
        parameters = {
            'Kt': self.x_est[3],
            'Ke': self.x_est[4],
            'R': self.x_est[5],
            'L': self.x_est[6]
        }

        return {
            'x_est': self.x_est.copy(),
            'P_est': self.P.copy(),
            'innovation': innovation,
            'parameters': parameters
        }

    def initialize(self, x0: np.ndarray, P0: np.ndarray):
        """
        Initialize the state estimate and covariance.

        Args:
            x0: Initial state estimate [theta, omega, i, Kt, Ke, R, L]
            P0: Initial error covariance matrix
        """
        self.x_est = x0.copy()
        self.P = P0.copy()

    def get_state_estimate(self) -> np.ndarray:
        """Get current state estimate."""
        return self.x_est.copy()

    def get_parameter_estimates(self) -> dict:
        """Get current parameter estimates."""
        return {
            'Kt': self.x_est[3],
            'Ke': self.x_est[4],
            'R': self.x_est[5],
            'L': self.x_est[6]
        }

    def generate_cpp_code(self, output_dir: str = "."):
        """
        Generate C++ code for EKF prediction and update steps.

        Args:
            output_dir: Directory to save generated C++ files
        """
        import os

        # Symbolic variables for code generation
        x = ca.SX.sym('x', self.n_states)
        u = ca.SX.sym('u', self.n_inputs)
        z = ca.SX.sym('z', self.n_measurements)
        P = ca.SX.sym('P', self.n_states, self.n_states)
        Q = ca.SX.sym('Q', self.n_states, self.n_states)
        R_noise = ca.SX.sym('R', self.n_measurements, self.n_measurements)

        # Prediction step
        x_pred = self.f_func(x, u)
        F = self.F_func(x, u)
        P_pred = F @ P @ F.T + Q

        # Update step
        H = self.H_func(x_pred)
        z_pred = self.h_func(x_pred)
        innovation = z - z_pred
        S = H @ P_pred @ H.T + R_noise
        K = P_pred @ H.T @ ca.inv(S)
        x_updated = x_pred + K @ innovation
        P_updated = (ca.SX.eye(self.n_states) - K @ H) @ P_pred

        # Create functions for code generation
        predict_func = ca.Function('ekf_predict',
                                   [x, u, P, Q],
                                   [x_pred, P_pred],
                                   ['x', 'u', 'P', 'Q'],
                                   ['x_pred', 'P_pred'])

        update_func = ca.Function('ekf_update',
                                 [x_pred, P_pred, z, R_noise],
                                 [x_updated, P_updated, innovation],
                                 ['x_pred', 'P_pred', 'z', 'R'],
                                 ['x_est', 'P_est', 'innovation'])

        # Additional utility functions
        measurement_func = ca.Function('measurement_model',
                                      [x],
                                      [self.h_func(x)],
                                      ['x'],
                                      ['z'])

        dynamics_func = ca.Function('dynamics_model',
                                   [x, u],
                                   [self.f_func(x, u)],
                                   ['x', 'u'],
                                   ['x_next'])

        # Generate C++ code
        cpp_file = os.path.join(output_dir, "motor_ekf.cpp")
        codegen = ca.CodeGenerator(cpp_file, dict(cpp=True, with_header=True))
        codegen.add(predict_func)
        codegen.add(update_func)
        codegen.add(measurement_func)
        codegen.add(dynamics_func)
        codegen.generate()

        print(f"Generated C++ code at: {cpp_file}")
        print(f"Generated header at: {cpp_file.replace('.cpp', '.hpp')}")
        print("\nGenerated functions:")
        print("  - ekf_predict(x, u, P, Q) -> (x_pred, P_pred)")
        print("  - ekf_update(x_pred, P_pred, z, R) -> (x_est, P_est, innovation)")
        print("  - measurement_model(x) -> z")
        print("  - dynamics_model(x, u) -> x_next")

        return cpp_file


def create_default_noise_matrices(state_noise_std: dict = None,
                                  meas_noise_std: dict = None) -> Tuple[np.ndarray, np.ndarray]:
    """
    Create default process and measurement noise covariance matrices.

    Args:
        state_noise_std: Dictionary of standard deviations for each state
        meas_noise_std: Dictionary of standard deviations for each measurement

    Returns:
        Q: Process noise covariance matrix
        R: Measurement noise covariance matrix
    """
    # Default process noise standard deviations
    if state_noise_std is None:
        state_noise_std = {
            'theta': 1e-4,      # Angle process noise
            'omega': 1e-2,      # Velocity process noise
            'i': 1e-2,          # Current process noise
            'Kt': 1e-8,         # Kt parameter drift (very slow)
            'Ke': 1e-8,         # Ke parameter drift (very slow)
            'R': 1e-7,          # R parameter drift (very slow)
            'L': 1e-9           # L parameter drift (very slow)
        }

    # Default measurement noise standard deviations
    if meas_noise_std is None:
        meas_noise_std = {
            'theta': 0.01,      # Encoder quantization + noise (rad)
            'i': 0.05           # Current sensor noise (A)
        }

    # Build Q matrix
    Q = np.diag([
        state_noise_std['theta']**2,
        state_noise_std['omega']**2,
        state_noise_std['i']**2,
        state_noise_std['Kt']**2,
        state_noise_std['Ke']**2,
        state_noise_std['R']**2,
        state_noise_std['L']**2
    ])

    # Build R matrix
    R = np.diag([
        meas_noise_std['theta']**2,
        meas_noise_std['i']**2
    ])

    return Q, R
