"""
Demonstration of motor parameter estimation improvement techniques.

Shows three approaches:
1. Calibration only (offline tests)
2. Two-stage online estimation (electrical then mechanical)
3. Combined (calibration + two-stage estimation)
"""

import numpy as np
import matplotlib.pyplot as plt
import sys
import os
import argparse

sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), '../..')))

from python_modelling.src.motor_system import MotorSystem
from python_modelling.src.motor_calibration import MotorCalibration, create_initial_estimate_from_calibration
from python_modelling.src.motor_two_stage_estimator import TwoStageMotorEstimator
from python_modelling.src.mock_sensor import MockSensor


def run_calibration_demo(use_noisy_sensors: bool = True):
    """Demonstrate offline calibration tests."""
    print("\n" + "="*70)
    print("DEMONSTRATION: OFFLINE CALIBRATION")
    print("="*70)

    # True motor parameters
    true_params = {
        'rotor_inertia': 1e-4,
        'damping': 1e-5,
        'motor_k_emf': 0.35,
        'motor_k_torque': 0.38,
        'motor_inductance': 2e-3,
        'motor_resistance': 4.2,
        'motor_gearbox': 1.0,
        'motor_current_limit': 2.0
    }

    # Create motor system with optional noisy sensors
    if use_noisy_sensors:
        print("Using noisy sensors (realistic calibration):")
        print("  - Current sensor noise: 0.05 A (1σ)")
        print("  - Encoder quantization: 2048 steps/rev (~0.003 rad)")
        print()

        # Create sensors with noise
        angle_sensor = MockSensor(
            noise=True,
            magnitude=0.001,  # Small additional noise (rad)
            resolution=2*np.pi/2048  # 2048 steps per revolution
        )
        current_sensor = MockSensor(
            noise=True,
            magnitude=0.05  # 50 mA noise (A)
        )

        motor = MotorSystem(
            rotor_inertia=true_params['rotor_inertia'],
            damping=true_params['damping'],
            motor_k_emf=true_params['motor_k_emf'],
            motor_k_torque=true_params['motor_k_torque'],
            motor_inductance=true_params['motor_inductance'],
            motor_resistance=true_params['motor_resistance'],
            motor_gearbox=true_params['motor_gearbox'],
            motor_current_limit=true_params['motor_current_limit'],
            angle_sensor=angle_sensor,
            velocity_sensor=current_sensor  # Reuse for current measurement
        )
    else:
        print("Using ideal sensors (no noise)")
        print()
        motor = MotorSystem(**{k: v for k, v in true_params.items()})

    # Run calibration
    calibrator = MotorCalibration(motor, verbose=True, use_sensors=use_noisy_sensors)
    estimates = calibrator.run_full_calibration()

    # Show results
    print("\n" + "="*70)
    print("CALIBRATION ACCURACY")
    print("="*70)
    print(f"{'Parameter':<10} {'True':<12} {'Estimated':<12} {'Error':<10}")
    print("-"*70)
    print(f"{'R (Ω)':<10} {true_params['motor_resistance']:<12.4f} {estimates['R']:<12.4f} {abs(estimates['R']-true_params['motor_resistance'])/true_params['motor_resistance']*100:>8.1f}%")
    print(f"{'L (μH)':<10} {true_params['motor_inductance']*1e6:<12.2f} {estimates['L']*1e6:<12.2f} {abs(estimates['L']-true_params['motor_inductance'])/true_params['motor_inductance']*100:>8.1f}%")
    print(f"{'Ke (V·s/rad)':<10} {true_params['motor_k_emf']:<12.4f} {estimates['Ke']:<12.4f} {abs(estimates['Ke']-true_params['motor_k_emf'])/true_params['motor_k_emf']*100:>8.1f}%")
    print("="*70)

    # Plot results
    calibrator.plot_results()

    return estimates


def run_two_stage_demo():
    """Demonstrate two-stage online estimation."""
    print("\n" + "="*70)
    print("DEMONSTRATION: TWO-STAGE ONLINE ESTIMATION")
    print("="*70)

    Ts = 0.002
    T_sim = 10.0
    N = int(T_sim / Ts)

    # True parameters
    true_params = {
        'rotor_inertia': 1e-4,
        'damping': 1e-5,
        'motor_k_emf': 0.35,
        'motor_k_torque': 0.38,
        'motor_inductance': 2e-3,
        'motor_resistance': 4.2,
        'motor_gearbox': 1.0,
        'motor_current_limit': 2.0
    }

    # Create true motor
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
    true_motor.init([0, 0, 0])

    # Create two-stage estimator
    estimator = TwoStageMotorEstimator(
        rotor_inertia=true_params['rotor_inertia'],
        damping=true_params['damping'],
        motor_gearbox=true_params['motor_gearbox'],
        motor_current_limit=true_params['motor_current_limit'],
        ts=Ts,
        stage1_duration=1000  # 2 seconds in stage 1
    )

    # Initialize with 10% error
    initial_guess = {
        'R': true_params['motor_resistance'] * 1.1,
        'L': true_params['motor_inductance'] * 1.1,
        'Ke': true_params['motor_k_emf'] * 0.9,
        'Kt': true_params['motor_k_torque'] * 0.9
    }
    estimator.initialize(initial_guess)

    # Storage
    time = np.zeros(N)
    params_est = {key: np.zeros(N) for key in ['R', 'L', 'Ke', 'Kt']}
    stage = np.zeros(N)

    # Voltage input
    def get_voltage(t):
        if t < 1.5:
            return 6.0
        elif t < 2.5:
            return -4.0
        elif t < 5.0:
            return 5.0 * np.sin(2 * np.pi * 1.0 * t)
        elif t < 7.0:
            return 4.0
        else:
            return 0.0

    print("\nRunning two-stage estimation...")

    # Simulate
    for k in range(N):
        t = k * Ts
        time[k] = t

        V = get_voltage(t)
        u = np.array([V, 0.0])

        # Noisy measurements
        angle_meas = true_motor.state[0] + np.random.normal(0, 0.01)
        current_meas = true_motor.state[2] + np.random.normal(0, 0.05)
        z = np.array([angle_meas, current_meas])

        # EKF step
        result = estimator.step(u, z)

        # Store
        for key in ['R', 'L', 'Ke', 'Kt']:
            params_est[key][k] = result['parameters'][key]
        stage[k] = result['stage']

        # Step true system
        true_motor.step(Ts, V, 0.0)

    # Results
    print("\nFinal estimates:")
    print(f"  R  = {params_est['R'][-1]:.4f} Ω (true: {true_params['motor_resistance']:.4f}, error: {abs(params_est['R'][-1]-true_params['motor_resistance'])/true_params['motor_resistance']*100:.1f}%)")
    print(f"  L  = {params_est['L'][-1]*1e6:.2f} μH (true: {true_params['motor_inductance']*1e6:.2f}, error: {abs(params_est['L'][-1]-true_params['motor_inductance'])/true_params['motor_inductance']*100:.1f}%)")
    print(f"  Ke = {params_est['Ke'][-1]:.4f} V·s/rad (true: {true_params['motor_k_emf']:.4f}, error: {abs(params_est['Ke'][-1]-true_params['motor_k_emf'])/true_params['motor_k_emf']*100:.1f}%)")
    print(f"  Kt = {params_est['Kt'][-1]:.4f} N·m/A (true: {true_params['motor_k_torque']:.4f}, error: {abs(params_est['Kt'][-1]-true_params['motor_k_torque'])/true_params['motor_k_torque']*100:.1f}%)")

    # Plot
    fig, axes = plt.subplots(2, 2, figsize=(12, 8))
    fig.suptitle('Two-Stage Parameter Estimation', fontsize=14, fontweight='bold')

    # Mark stage transition
    stage_change_idx = np.where(np.diff(stage) != 0)[0]
    if len(stage_change_idx) > 0:
        t_change = time[stage_change_idx[0]]
    else:
        t_change = None

    # R
    axes[0, 0].plot(time, params_est['R'], 'b-', linewidth=1.5, label='Estimated')
    axes[0, 0].axhline(true_params['motor_resistance'], color='r', linestyle='--', label='True')
    if t_change:
        axes[0, 0].axvline(t_change, color='g', linestyle=':', label='Stage 1→2')
    axes[0, 0].set_xlabel('Time (s)')
    axes[0, 0].set_ylabel('R (Ω)')
    axes[0, 0].set_title('Resistance')
    axes[0, 0].legend()
    axes[0, 0].grid(True, alpha=0.3)

    # L
    axes[0, 1].plot(time, params_est['L']*1e6, 'b-', linewidth=1.5, label='Estimated')
    axes[0, 1].axhline(true_params['motor_inductance']*1e6, color='r', linestyle='--', label='True')
    if t_change:
        axes[0, 1].axvline(t_change, color='g', linestyle=':', label='Stage 1→2')
    axes[0, 1].set_xlabel('Time (s)')
    axes[0, 1].set_ylabel('L (μH)')
    axes[0, 1].set_title('Inductance')
    axes[0, 1].legend()
    axes[0, 1].grid(True, alpha=0.3)

    # Ke
    axes[1, 0].plot(time, params_est['Ke'], 'b-', linewidth=1.5, label='Estimated')
    axes[1, 0].axhline(true_params['motor_k_emf'], color='r', linestyle='--', label='True')
    if t_change:
        axes[1, 0].axvline(t_change, color='g', linestyle=':', label='Stage 1→2')
    axes[1, 0].set_xlabel('Time (s)')
    axes[1, 0].set_ylabel('Ke (V·s/rad)')
    axes[1, 0].set_title('Back-EMF Constant')
    axes[1, 0].legend()
    axes[1, 0].grid(True, alpha=0.3)

    # Kt
    axes[1, 1].plot(time, params_est['Kt'], 'b-', linewidth=1.5, label='Estimated')
    axes[1, 1].axhline(true_params['motor_k_torque'], color='r', linestyle='--', label='True')
    if t_change:
        axes[1, 1].axvline(t_change, color='g', linestyle=':', label='Stage 1→2')
    axes[1, 1].set_xlabel('Time (s)')
    axes[1, 1].set_ylabel('Kt (N·m/A)')
    axes[1, 1].set_title('Torque Constant')
    axes[1, 1].legend()
    axes[1, 1].grid(True, alpha=0.3)

    plt.tight_layout()
    plt.show()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Motor parameter estimation improvements demo')
    parser.add_argument('--mode', choices=['calibration', 'two-stage', 'both'], default='both',
                       help='Which demonstration to run')
    parser.add_argument('--no-noise', action='store_true',
                       help='Use ideal sensors without noise (for calibration mode)')

    args = parser.parse_args()

    if args.mode in ['calibration', 'both']:
        run_calibration_demo(use_noisy_sensors=not args.no_noise)

    if args.mode in ['two-stage', 'both']:
        run_two_stage_demo()
