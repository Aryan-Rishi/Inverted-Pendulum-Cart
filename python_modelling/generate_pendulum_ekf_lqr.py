"""
Generate C++ code for Arduino from CasADi for Pendulum EKF & LQR.
This mirrors the teammate's motor characterization script but targets the 6-state pendulum system.
"""

import numpy as np
import casadi as ca
import os
import sys

# Add python_modelling to path to import pend_system
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '..')))
from python_modelling.src.pend_system import CartPendulumSystem
from python_modelling.src.mock_sensor import MockSensor

def generate_pendulum_cpp():
    print("Generating C++ code for Arduino Pendulum EKF & LQR...")

    # Initialise system with same numeric params as main simulation
    # Two motors
    system = CartPendulumSystem(
        ts=-1,  # Continuous
        pend_damp=0.01,
        position_sensor=MockSensor(noise=False),
        angle_sensor=MockSensor(noise=False),
        motor_current_limit=50.0, # High limit
        motor_k_emf=[1.46, 1.46],
        motor_k_torque=[0.26, 0.26],
        motor_inductance=[4.982e-3, 4.982e-3],
        motor_resistance=[4.092, 4.092]
    )

    n_states = 6  # [x, x_dot, theta, theta_dot, i1, i2]
    n_meas = 4    # [x, theta, i1, i2] (from encoders and current sensors)
    n_inputs = 2  # [V1, V2] (No disturbance T_load for control law)

    # Symbolic variables
    x = ca.SX.sym('x', n_states)
    u = ca.SX.sym('u', n_inputs) # Motor voltages
    P = ca.SX.sym('P', n_states, n_states)
    Q = ca.SX.sym('Q', n_states, n_states)
    R_noise = ca.SX.sym('R_noise', n_meas, n_meas)
    z = ca.SX.sym('z', n_meas)
    
    # LQR specifics
    K_lqr = ca.SX.sym('K_lqr', n_inputs, n_states)
    target_pos = ca.SX.sym('target_pos', 1)

    Ts = ca.SX.sym('Ts', 1)  # Timestep as input param

    # Continuous dynamics (f_cont: dxdt)
    f_cont = system.dxdt(0, x, u, 0)
    
    # Discrete-time dynamics (Euler) for EKF
    x_next = x + f_cont * Ts

    # State transition Jacobian (F)
    F = ca.jacobian(x_next, x)

    # Measurement model: We measure x (pos), theta (angle), and i1, i2 (currents)
    h = ca.vertcat(x[0], x[2], x[4], x[5])
    H = ca.jacobian(h, x)

    # ========================================================================
    # EKF PREDICTION
    # ========================================================================
    x_pred = x_next
    P_pred = F @ P @ F.T + Q

    predict_func = ca.Function('ekf_predict',
                               [x, u, P, Q, Ts],
                               [x_pred, P_pred],
                               ['x', 'u', 'P', 'Q', 'Ts'],
                               ['x_pred', 'P_pred'])

    # ========================================================================
    # EKF UPDATE
    # ========================================================================
    x_pred_sym = ca.SX.sym('x_pred', n_states)
    P_pred_sym = ca.SX.sym('P_pred', n_states, n_states)

    h_pred = ca.vertcat(x_pred_sym[0], x_pred_sym[2], x_pred_sym[4], x_pred_sym[5])
    innovation = z - h_pred

    H_pred = ca.jacobian(ca.vertcat(x_pred_sym[0], x_pred_sym[2], x_pred_sym[4], x_pred_sym[5]), x_pred_sym)
    S = H_pred @ P_pred_sym @ H_pred.T + R_noise
    K_kf = P_pred_sym @ H_pred.T @ ca.inv(S)

    x_updated = x_pred_sym + K_kf @ innovation
    I_mat = ca.SX.eye(n_states)
    P_updated = (I_mat - K_kf @ H_pred) @ P_pred_sym

    update_func = ca.Function('ekf_update',
                              [x_pred_sym, P_pred_sym, z, R_noise],
                              [x_updated, P_updated, innovation, K_kf],
                              ['x_pred', 'P_pred', 'z', 'R'],
                              ['x_est', 'P_est', 'innovation', 'K'])

    # ========================================================================
    # LQR CONTROL CALCULATION
    # ========================================================================
    # Calculate control effort: u = -K * (x - target_state)
    target_state = ca.vertcat(target_pos, 0, 0, 0, 0, 0)
    state_error = x - target_state
    
    u_lqr = -K_lqr @ state_error
    
    # Optional constraint clipping could happen here or in C++, but C++ is easier.
    
    lqr_func = ca.Function('lqr_update',
                           [x, K_lqr, target_pos],
                           [u_lqr],
                           ['x', 'K', 'target'],
                           ['u'])

    # ========================================================================
    # CODE GENERATION
    # ========================================================================
    output_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "../arduino/inverted_pendulum_control"))
    os.makedirs(output_dir, exist_ok=True)

    # Change to output dir so CasADi writes files there natively without path issues
    old_cwd = os.getcwd()
    os.chdir(output_dir)

    code_gen = ca.CodeGenerator('pendulum_ekf_lqr.cpp', {'cpp': True, 'with_header': True})
    code_gen.add(predict_func)
    code_gen.add(update_func)
    code_gen.add(lqr_func)

    code_gen.generate()
    os.chdir(old_cwd)

    print(f"Generated C++ code in {output_dir}/pendulum_ekf_lqr.cpp")
    print(f"Generated header in {output_dir}/pendulum_ekf_lqr.h")

if __name__ == '__main__':
    generate_pendulum_cpp()
