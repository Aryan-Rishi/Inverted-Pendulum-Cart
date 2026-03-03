"""
Generate C++ code for Arduino from CasADi Kalman filter.
Creates optimized C functions for embedded use.
"""

import numpy as np
import casadi as ca
import os

def generate_kalman_cpp():
    """Generate C++ code for motor parameter estimation Kalman filter."""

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

    # Create CasADi functions
    f_func = ca.Function('dynamics', [x, u], [x_next],
                        ['x', 'u'], ['x_next'])

    F_func = ca.Function('jacobian_F', [x, u], [F],
                        ['x', 'u'], ['F'])

    h_func = ca.Function('measurement', [x], [h],
                        ['x'], ['h'])

    H_func = ca.Function('jacobian_H', [x], [H],
                        ['x'], ['H'])

    # Generate C code
    output_dir = "../arduino/MotorKalmanEstimation"
    os.makedirs(output_dir, exist_ok=True)

    # Generate with C code generator
    code_gen = ca.CodeGenerator('motor_ekf.c', {'cpp': False, 'with_header': True})
    code_gen.add(f_func)
    code_gen.add(F_func)
    code_gen.add(h_func)
    code_gen.add(H_func)

    # Generate files
    code_gen.generate(output_dir + "/")

    print(f"Generated C code in {output_dir}/motor_ekf.c")
    print(f"Generated header in {output_dir}/motor_ekf.h")

    # Also generate info file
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
        f.write("Functions:\n")
        f.write("  dynamics(x, u) -> x_next\n")
        f.write("  jacobian_F(x, u) -> F (7x7)\n")
        f.write("  measurement(x) -> h\n")
        f.write("  jacobian_H(x) -> H (2x7)\n")

    print("Done!")
    return output_dir

if __name__ == '__main__':
    generate_kalman_cpp()
