"""
Generate C++ code for Arduino from CasADi Kalman filter.
Creates optimized C++ functions for complete EKF prediction and update steps.
"""

import numpy as np
import casadi as ca
import os

def generate_kalman_cpp():
    """Generate C++ code for complete EKF with all matrix operations in CasADi."""

    print("Generating C++ code for Arduino Kalman filter...")

    # Motor parameters (constants)
    J = 1e-4  # Will be defined in Arduino code
    b = 1e-5
    G = 1.0
    Ts = 0.001  # 1ms sample time for Arduino

    # State: [theta, omega, i, R, L, Ke, Kt]
    n_states = 7
    n_meas = 2  # [theta, i]
    n_inputs = 2  # [V, T_load]

    # Symbolic variables
    x = ca.SX.sym('x', n_states)
    u = ca.SX.sym('u', n_inputs)
    P = ca.SX.sym('P', n_states, n_states)
    Q = ca.SX.sym('Q', n_states, n_states)
    R_noise = ca.SX.sym('R', n_meas, n_meas)
    z = ca.SX.sym('z', n_meas)

    # Extract states
    theta = x[0]
    omega = x[1]
    i = x[2]
    R = x[3]
    L = x[4]
    Ke = x[5]
    Kt = x[6]

    # Extract inputs
    V = u[0]
    T_load = u[1]

    # Dynamics (continuous time)
    dtheta_dt = omega
    domega_dt = (Kt * G * i - b * omega - T_load) / J
    di_dt = (V - Ke * G * omega - R * i) / L
    dR_dt = 0
    dL_dt = 0
    dKe_dt = 0
    dKt_dt = 0

    f_cont = ca.vertcat(dtheta_dt, domega_dt, di_dt, dR_dt, dL_dt, dKe_dt, dKt_dt)

    # Discrete-time dynamics (Euler)
    x_next = x + f_cont * Ts

    # State transition Jacobian
    F = ca.jacobian(x_next, x)

    # Measurement model
    h = ca.vertcat(theta, i)

    # Measurement Jacobian
    H = ca.jacobian(h, x)

    # ========================================================================
    # EKF PREDICTION STEP (all matrix operations in CasADi)
    # ========================================================================

    # Predict state: x_pred = f(x, u)
    x_pred = x_next

    # Predict covariance: P_pred = F*P*F' + Q
    P_pred = F @ P @ F.T + Q

    # Create prediction function
    predict_func = ca.Function('ekf_predict',
                               [x, u, P, Q],
                               [x_pred, P_pred],
                               ['x', 'u', 'P', 'Q'],
                               ['x_pred', 'P_pred'])

    # ========================================================================
    # EKF UPDATE STEP (all matrix operations in CasADi)
    # ========================================================================

    # New symbolic variable for predicted state (for update function)
    x_pred_sym = ca.SX.sym('x_pred', n_states)
    P_pred_sym = ca.SX.sym('P_pred', n_states, n_states)

    # Measurement model at predicted state
    h_pred = ca.vertcat(x_pred_sym[0], x_pred_sym[2])  # [theta, i]

    # Innovation
    innovation = z - h_pred

    # Compute H at predicted state
    H_pred = ca.jacobian(ca.vertcat(x_pred_sym[0], x_pred_sym[2]), x_pred_sym)

    # Innovation covariance: S = H*P_pred*H' + R
    S = H_pred @ P_pred_sym @ H_pred.T + R_noise

    # Kalman gain: K = P_pred*H' * inv(S)
    K = P_pred_sym @ H_pred.T @ ca.inv(S)

    # Update state: x_updated = x_pred + K*innovation
    x_updated = x_pred_sym + K @ innovation

    # Update covariance: P_updated = (I - K*H) * P_pred
    I = ca.SX.eye(n_states)
    P_updated = (I - K @ H_pred) @ P_pred_sym

    # Create update function
    update_func = ca.Function('ekf_update',
                             [x_pred_sym, P_pred_sym, z, R_noise],
                             [x_updated, P_updated, innovation, K],
                             ['x_pred', 'P_pred', 'z', 'R'],
                             ['x_est', 'P_est', 'innovation', 'K'])

    # ========================================================================
    # UTILITY FUNCTIONS
    # ========================================================================

    # Just dynamics (for reference)
    dynamics_func = ca.Function('dynamics',
                               [x, u],
                               [x_next],
                               ['x', 'u'],
                               ['x_next'])

    # Measurement model
    measurement_func = ca.Function('measurement',
                                  [x],
                                  [h],
                                  ['x'],
                                  ['h'])

    # No parameter constraint function - done in Arduino for easy tuning

    # ========================================================================
    # CODE GENERATION
    # ========================================================================

    output_dir = "../arduino/MotorKalmanEstimation"
    os.makedirs(output_dir, exist_ok=True)

    # Generate C++ code
    code_gen = ca.CodeGenerator('motor_ekf.cpp', {'cpp': True, 'with_header': True})
    code_gen.add(predict_func)
    code_gen.add(update_func)
    code_gen.add(dynamics_func)
    code_gen.add(measurement_func)

    # Generate files
    code_gen.generate(output_dir + "/")

    print(f"Generated C++ code in {output_dir}/motor_ekf.cpp")
    print(f"Generated header in {output_dir}/motor_ekf.h")

    # Generate info file
    with open(f"{output_dir}/kalman_info.txt", 'w') as f:
        f.write("Motor EKF Generated Code\n")
        f.write("========================\n\n")
        f.write(f"State vector (n={n_states}):\n")
        f.write("  x[0] = theta (rad)\n")
        f.write("  x[1] = omega (rad/s)\n")
        f.write("  x[2] = i (A)\n")
        f.write("  x[3] = R (Ohm)\n")
        f.write("  x[4] = L (H)\n")
        f.write("  x[5] = Ke (V·s/rad)\n")
        f.write("  x[6] = Kt (N·m/A)\n\n")
        f.write(f"Measurements (n={n_meas}):\n")
        f.write("  z[0] = theta (rad)\n")
        f.write("  z[1] = i (A)\n\n")
        f.write(f"Inputs (n={n_inputs}):\n")
        f.write("  u[0] = V (Volts)\n")
        f.write("  u[1] = T_load (N·m)\n\n")
        f.write("Generated Functions:\n")
        f.write("===================\n\n")
        f.write("ekf_predict(x, u, P, Q)\n")
        f.write("  Inputs:\n")
        f.write("    x[7]      - state vector\n")
        f.write("    u[2]      - input vector\n")
        f.write("    P[7][7]   - error covariance (flattened)\n")
        f.write("    Q[7][7]   - process noise covariance (flattened)\n")
        f.write("  Outputs:\n")
        f.write("    x_pred[7]   - predicted state\n")
        f.write("    P_pred[7][7] - predicted covariance (flattened)\n\n")
        f.write("ekf_update(x_pred, P_pred, z, R)\n")
        f.write("  Inputs:\n")
        f.write("    x_pred[7]    - predicted state\n")
        f.write("    P_pred[7][7] - predicted covariance (flattened)\n")
        f.write("    z[2]         - measurements\n")
        f.write("    R[2][2]      - measurement noise covariance (flattened)\n")
        f.write("  Outputs:\n")
        f.write("    x_est[7]     - updated state estimate\n")
        f.write("    P_est[7][7]  - updated covariance (flattened)\n")
        f.write("    innovation[2] - measurement innovation\n")
        f.write("    K[7][2]      - Kalman gain (flattened)\n\n")
        f.write("dynamics(x, u) -> x_next\n")
        f.write("  State propagation (for reference)\n\n")
        f.write("measurement(x) -> h\n")
        f.write("  Measurement model (for reference)\n\n")
        f.write("Note on parameter constraints:\n")
        f.write("  Parameter constraints are applied in ekf_wrapper.h (Arduino code)\n")
        f.write("  This allows easy tuning without regenerating C++ code.\n")
        f.write("\nNote: Matrices are stored in row-major flattened format.\n")
        f.write("Example: P[7][7] is passed as P[49] where P[i*7+j] = P[i][j]\n")

    print("Done!")
    print("\nGenerated functions:")
    print("  - ekf_predict(x, u, P, Q) -> (x_pred, P_pred)")
    print("  - ekf_update(x_pred, P_pred, z, R) -> (x_est, P_est, innovation, K)")
    print("  - dynamics(x, u) -> x_next (reference)")
    print("  - measurement(x) -> h (reference)")
    print("\nParameter constraints are in ekf_wrapper.h (easy to modify!)")

    return output_dir

if __name__ == '__main__':
    generate_kalman_cpp()
