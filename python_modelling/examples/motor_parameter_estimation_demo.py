"""
Demo script for motor parameter estimation using Extended Kalman Filter.

This script demonstrates:
1. Simulating a motor with known parameters
2. Adding sensor noise (encoder quantization + current sensor noise)
3. Using EKF to estimate motor parameters in real-time
4. Generating C++ code for embedded implementation
"""

import numpy as np
import matplotlib.pyplot as plt
import sys
import os

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))

from python_modelling.src.motor_system import MotorSystem
from python_modelling.src.motor_parameter_estimator import (
    MotorParameterEstimator,
    create_default_noise_matrices
)


def quantize_encoder(angle: float, encoder_steps: int = 2048) -> float:
    """
    Simulate encoder quantization.

    Args:
        angle: True angle in radians
        encoder_steps: Number of encoder steps per revolution

    Returns:
        Quantized angle in radians
    """
    steps_per_rad = encoder_steps / (2 * np.pi)
    step = np.round(angle * steps_per_rad)
    return (step / steps_per_rad)


def add_measurement_noise(angle: float, current: float,
                          angle_noise_std: float = 0.01,
                          current_noise_std: float = 0.05,
                          encoder_steps: int = 2048) -> tuple:
    """
    Add measurement noise and encoder quantization.

    Args:
        angle: True angle (rad)
        current: True current (A)
        angle_noise_std: Angle measurement noise std dev (rad)
        current_noise_std: Current measurement noise std dev (A)
        encoder_steps: Encoder resolution (steps per revolution)

    Returns:
        Noisy angle and current measurements
    """
    # Quantize angle (encoder effect)
    angle_quantized = quantize_encoder(angle, encoder_steps)
    # Add noise to angle
    angle_measured = angle_quantized + np.random.normal(0, angle_noise_std)

    # Add noise to current
    current_measured = current + np.random.normal(0, current_noise_std)

    return angle_measured, current_measured


def run_parameter_estimation_demo(generate_cpp: bool = False):
    """Run motor parameter estimation demonstration."""

    # Simulation parameters
    Ts = 0.002  # Sample time (2 ms)
    T_sim = 20.0  # Simulation duration (s)
    N = int(T_sim / Ts)

    # True motor parameters
    true_params = {
        'rotor_inertia': 1e-4,
        'damping': 1e-5,
        'motor_k_emf': 0.35,
        'motor_k_torque': 0.38,
        'motor_inductance': 2e-3,  # 2 mH (more realistic for DC motor)
        'motor_resistance': 4.2,
        'motor_gearbox': 1.0,
        'motor_current_limit': 2.0  # Increased current limit
    }

    # Create true motor system
    true_motor = MotorSystem(
        rotor_inertia=true_params['rotor_inertia'],
        damping=true_params['damping'],
        motor_k_emf=true_params['motor_k_emf'],
        motor_k_torque=true_params['motor_k_torque'],
        motor_inductance=true_params['motor_inductance'],
        motor_resistance=true_params['motor_resistance'],
        motor_gearbox=true_params['motor_gearbox'],
        motor_current_limit=true_params['motor_current_limit']
    )
    true_motor.init([0, 0, 0])  # Start at rest

    # Create parameter estimator with initial parameter guesses (10% error)
    estimator = MotorParameterEstimator(
        rotor_inertia=true_params['rotor_inertia'],
        damping=true_params['damping'],
        motor_gearbox=true_params['motor_gearbox'],
        motor_current_limit=true_params['motor_current_limit'],
        ts=Ts
    )

    # Initial state estimate: [theta, omega, i, Kt, Ke, R, L]
    x0 = np.array([
        0.0,  # theta
        0.0,  # omega
        0.0,  # i
        true_params['motor_k_torque'] * 0.9,  # Kt (10% error)
        true_params['motor_k_emf'] * 0.9,     # Ke (10% error)
        true_params['motor_resistance'] * 1.1,  # R (10% error)
        true_params['motor_inductance'] * 1.1   # L (10% error)
    ])

    # Initial covariance
    P0 = np.diag([
        0.01,   # theta uncertainty
        0.1,    # omega uncertainty
        0.1,    # i uncertainty
        0.01,  # Kt uncertainty (smaller, more confident)
        0.01,  # Ke uncertainty (smaller, more confident)
        0,    # R uncertainty (smaller, more confident)
        1e-5    # L uncertainty (smaller, more confident)
    ])

    estimator.initialize(x0, P0)

    # Create noise matrices
    Q, R = create_default_noise_matrices()

    # Storage for results
    time = np.zeros(N)
    true_states = np.zeros((N, 3))
    measurements = np.zeros((N, 2))
    estimated_states = np.zeros((N, 7))
    estimated_params = {key: np.zeros(N) for key in ['Kt', 'Ke', 'R', 'L']}
    voltage_input = np.zeros(N)

    # Input voltage profile (varied excitation to help parameter estimation)
    def get_voltage(t):
        if t < 1.5:
            return 6.0  # High voltage start
        elif t < 2.0:
            return 0.0  # Coast to observe back-EMF
        elif t < 3.5:
            return -4.0  # Reverse
        elif t < 4.0:
            return 0.0  # Coast again
        elif t < 6.0:
            return 5.0 * np.sin(2 * np.pi * 1.0 * t)  # Sinusoidal (faster)
        elif t < 7.0:
            return 3.0  # Medium voltage
        elif t < 8.5:
            return 5.0  # Higher voltage
        elif t < 10:
            return 6.0  # High voltage start
        elif t < 10.5:
            return 0.0  # Coast to observe back-EMF
        elif t < 12:
            return -4.0  # Reverse
        elif t < 12.5:
            return 0.0  # Coast again
        elif t < 14.5:
            return 5.0 * np.sin(2 * np.pi * 1.0 * t)  # Sinusoidal (faster)
        elif t < 15.5:
            return 3.0  # Medium voltage
        elif t < 17:
            return 5.0  # Higher voltage
        else:
            return 0.0  # Final coast

    print("Running motor parameter estimation...")
    print(f"True parameters:")
    print(f"  Kt = {true_params['motor_k_torque']:.4f} N·m/A")
    print(f"  Ke = {true_params['motor_k_emf']:.4f} V·s/rad")
    print(f"  R = {true_params['motor_resistance']:.4f} Ω")
    print(f"  L = {true_params['motor_inductance']*1e6:.2f} μH")
    print(f"\nInitial parameter estimates:")
    print(f"  Kt = {x0[3]:.4f} N·m/A (error: {(x0[3]/true_params['motor_k_torque']-1)*100:.1f}%)")
    print(f"  Ke = {x0[4]:.4f} V·s/rad (error: {(x0[4]/true_params['motor_k_emf']-1)*100:.1f}%)")
    print(f"  R = {x0[5]:.4f} Ω (error: {(x0[5]/true_params['motor_resistance']-1)*100:.1f}%)")
    print(f"  L = {x0[6]*1e6:.2f} μH (error: {(x0[6]/true_params['motor_inductance']-1)*100:.1f}%)")
    print("\nSimulating...")

    # Simulation loop
    for k in range(N):
        t = k * Ts
        time[k] = t

        # Input
        V = get_voltage(t)
        T_load = 0.0  # No external load
        u = np.array([V, T_load])
        voltage_input[k] = V

        # Store true state
        true_states[k] = true_motor.state

        # Generate noisy measurements
        angle_meas, current_meas = add_measurement_noise(
            true_motor.state[0],
            true_motor.state[2],
            angle_noise_std=0.01,
            current_noise_std=0.05,
            encoder_steps=2048
        )
        z = np.array([angle_meas, current_meas])
        measurements[k] = z

        # EKF step
        result = estimator.step(u, z, Q, R)

        # Store estimates
        estimated_states[k] = result['x_est']
        for param_name, param_value in result['parameters'].items():
            estimated_params[param_name][k] = param_value

        # Step true system forward
        true_motor.step(Ts, V, T_load)

    print("Simulation complete!")
    print(f"\nFinal parameter estimates:")
    print(f"  Kt = {estimated_params['Kt'][-1]:.4f} N·m/A (error: {(estimated_params['Kt'][-1]/true_params['motor_k_torque']-1)*100:.1f}%)")
    print(f"  Ke = {estimated_params['Ke'][-1]:.4f} V·s/rad (error: {(estimated_params['Ke'][-1]/true_params['motor_k_emf']-1)*100:.1f}%)")
    print(f"  R = {estimated_params['R'][-1]:.4f} Ω (error: {(estimated_params['R'][-1]/true_params['motor_resistance']-1)*100:.1f}%)")
    print(f"  L = {estimated_params['L'][-1]*1e6:.2f} μH (error: {(estimated_params['L'][-1]/true_params['motor_inductance']-1)*100:.1f}%)")

    # Generate C++ code if requested
    if generate_cpp:
        print("\nGenerating C++ code...")
        output_dir = os.path.join(os.path.dirname(__file__), '..', 'generated')
        os.makedirs(output_dir, exist_ok=True)
        estimator.generate_cpp_code(output_dir)

    # Plotting
    fig, axes = plt.subplots(3, 2, figsize=(14, 10))
    fig.suptitle('Motor Parameter Estimation with EKF', fontsize=14, fontweight='bold')

    # Plot 1: Angle
    axes[0, 0].plot(time, true_states[:, 0], 'b-', label='True', linewidth=1.5)
    axes[0, 0].plot(time, measurements[:, 0], 'r.', label='Measured (quantized)', markersize=1, alpha=0.3)
    axes[0, 0].plot(time, estimated_states[:, 0], 'g--', label='Estimated', linewidth=1)
    axes[0, 0].set_xlabel('Time (s)')
    axes[0, 0].set_ylabel('Angle (rad)')
    axes[0, 0].set_title('Rotor Angle')
    axes[0, 0].legend()
    axes[0, 0].grid(True, alpha=0.3)

    # Plot 2: Angular velocity
    axes[0, 1].plot(time, true_states[:, 1], 'b-', label='True', linewidth=1.5)
    axes[0, 1].plot(time, estimated_states[:, 1], 'g--', label='Estimated', linewidth=1)
    axes[0, 1].set_xlabel('Time (s)')
    axes[0, 1].set_ylabel('Velocity (rad/s)')
    axes[0, 1].set_title('Angular Velocity')
    axes[0, 1].legend()
    axes[0, 1].grid(True, alpha=0.3)

    # Plot 3: Current
    axes[1, 0].plot(time, true_states[:, 2], 'b-', label='True', linewidth=1.5)
    axes[1, 0].plot(time, measurements[:, 1], 'r.', label='Measured (noisy)', markersize=1, alpha=0.3)
    axes[1, 0].plot(time, estimated_states[:, 2], 'g--', label='Estimated', linewidth=1)
    axes[1, 0].set_xlabel('Time (s)')
    axes[1, 0].set_ylabel('Current (A)')
    axes[1, 0].set_title('Motor Current')
    axes[1, 0].legend()
    axes[1, 0].grid(True, alpha=0.3)

    # Plot 4: Input voltage
    axes[1, 1].plot(time, voltage_input, 'k-', linewidth=1.5)
    axes[1, 1].set_xlabel('Time (s)')
    axes[1, 1].set_ylabel('Voltage (V)')
    axes[1, 1].set_title('Input Voltage')
    axes[1, 1].grid(True, alpha=0.3)

    # Plot 5: Parameter estimates (Kt, Ke)
    axes[2, 0].axhline(true_params['motor_k_torque'], color='b', linestyle='--', label='True Kt', linewidth=1)
    axes[2, 0].axhline(true_params['motor_k_emf'], color='r', linestyle='--', label='True Ke', linewidth=1)
    axes[2, 0].plot(time, estimated_params['Kt'], 'b-', label='Est. Kt', linewidth=1.5)
    axes[2, 0].plot(time, estimated_params['Ke'], 'r-', label='Est. Ke', linewidth=1.5)
    axes[2, 0].set_xlabel('Time (s)')
    axes[2, 0].set_ylabel('Parameter Value')
    axes[2, 0].set_title('Motor Constants (Kt, Ke)')
    axes[2, 0].legend()
    axes[2, 0].grid(True, alpha=0.3)

    # Plot 6: Parameter estimates (R, L)
    ax_R = axes[2, 1]
    ax_L = ax_R.twinx()

    ax_R.axhline(true_params['motor_resistance'], color='b', linestyle='--', label='True R', linewidth=1)
    line_R = ax_R.plot(time, estimated_params['R'], 'b-', label='Est. R', linewidth=1.5)
    ax_R.set_xlabel('Time (s)')
    ax_R.set_ylabel('Resistance (Ω)', color='b')
    ax_R.tick_params(axis='y', labelcolor='b')
    ax_R.set_title('Electrical Parameters (R, L)')
    ax_R.grid(True, alpha=0.3)

    ax_L.axhline(true_params['motor_inductance']*1e6, color='r', linestyle='--', label='True L', linewidth=1)
    line_L = ax_L.plot(time, estimated_params['L']*1e6, 'r-', label='Est. L', linewidth=1.5)
    ax_L.set_ylabel('Inductance (μH)', color='r')
    ax_L.tick_params(axis='y', labelcolor='r')

    # Combined legend
    lines = line_R + line_L
    labels = ['Est. R', 'Est. L']
    ax_R.legend(lines, labels, loc='upper right')

    plt.tight_layout()
    plt.show()


if __name__ == '__main__':
    import argparse

    parser = argparse.ArgumentParser(description='Motor parameter estimation demo')
    parser.add_argument('--generate-cpp', action='store_true',
                       help='Generate C++ code for embedded implementation')
    args = parser.parse_args()

    run_parameter_estimation_demo(generate_cpp=args.generate_cpp)
