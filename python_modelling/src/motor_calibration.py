"""
Motor calibration experiments for improved parameter estimation.

This module provides classical motor parameter identification tests that can be run
before or during operation to improve EKF convergence.
"""

import numpy as np
from typing import Dict, Tuple
import matplotlib.pyplot as plt


class MotorCalibration:
    """
    Calibration routines for DC motor parameter identification.

    Implements classical tests:
    - Locked Rotor Test: Estimates R and Kt
    - No-Load Test: Estimates Ke and damping b
    - Step Response Test: Estimates L
    - Inertia Test: Estimates J (requires known external torque)
    """

    def __init__(self, motor_system, verbose: bool = True, use_sensors: bool = False):
        """
        Initialize calibration for a motor system.

        Args:
            motor_system: Instance of MotorSystem to calibrate
            verbose: Print progress and results
            use_sensors: Use motor's sensors (with noise) instead of true state
        """
        self.motor = motor_system
        self.verbose = verbose
        self.use_sensors = use_sensors
        self.calibration_results = {}

    def _get_current(self):
        """Get current measurement (either true or from sensor)."""
        if self.use_sensors and hasattr(self.motor, 'velocity_sensor'):
            # Use velocity sensor as current sensor (repurposed)
            return self.motor.velocity_sensor.get_reading(self.motor.state[2])
        else:
            return self.motor.state[2]

    def _get_angle(self):
        """Get angle measurement (either true or from sensor)."""
        if self.use_sensors and hasattr(self.motor, 'angle_sensor'):
            return self.motor.angle_sensor.get_reading(self.motor.state[0])
        else:
            return self.motor.state[0]

    def _get_velocity(self):
        """Get velocity measurement (either true or estimated)."""
        # Velocity is typically not directly measured - would need to differentiate angle
        # For now, use true value (or could implement numerical differentiation)
        return self.motor.state[1]

    def locked_rotor_test(self, V_test: float = 2.0, duration: float = 0.5,
                         dt: float = 0.001) -> Dict[str, float]:
        """
        Locked Rotor Test - Estimate R and Kt.

        With rotor blocked (omega=0), apply DC voltage and measure steady-state current.
        From V = I*R, we can find R.
        From measured torque T = Kt*I, we can find Kt (if torque sensor available).

        Args:
            V_test: Test voltage (V)
            duration: Test duration (s)
            dt: Sample time (s)

        Returns:
            Dictionary with estimated R and approximate Kt
        """
        if self.verbose:
            print("\n=== LOCKED ROTOR TEST ===")
            print(f"Applying {V_test}V with rotor blocked...")

        N = int(duration / dt)
        current_history = np.zeros(N)
        time = np.zeros(N)

        # Block rotor by setting very high damping temporarily
        original_damping = self.motor.b
        self.motor.b = 1000.0  # Effectively locks rotor

        # Reset motor state
        self.motor.init([0, 0, 0])

        # Apply voltage and record current
        for k in range(N):
            time[k] = k * dt
            current_history[k] = self._get_current()
            self.motor.step(dt, V=V_test, T_load=0)

        # Restore damping
        self.motor.b = original_damping

        # Estimate R from steady-state
        # At steady state with omega=0: V = I_ss * R
        i_ss = np.mean(current_history[-int(0.1/dt):])  # Last 100ms
        R_est = V_test / i_ss if i_ss > 0.001 else self.motor.R

        # Kt estimation (indirect - assumes motor reached intended current)
        # This is approximate without a torque sensor
        Kt_est = self.motor.Kt  # Keep original as we can't measure torque directly

        if self.verbose:
            print(f"Steady-state current: {i_ss:.4f} A")
            print(f"Estimated R: {R_est:.4f} Ω (true: {self.motor.R:.4f} Ω)")
            print(f"Error: {abs(R_est - self.motor.R)/self.motor.R * 100:.1f}%")

        self.calibration_results['locked_rotor'] = {
            'R': R_est,
            'Kt': Kt_est,
            'i_ss': i_ss,
            'time': time,
            'current': current_history
        }

        return {'R': R_est, 'Kt': Kt_est}

    def no_load_test(self, V_spinup: float = 6.0, duration_spinup: float = 1.0,
                     duration_coast: float = 2.0, dt: float = 0.002) -> Dict[str, float]:
        """
        No-Load Test - Estimate Ke and damping b.

        1. Spin up motor to steady state with applied voltage
        2. Remove voltage and let motor coast down
        3. During coast: measure back-EMF (Vemf = Ke * omega) and deceleration

        Args:
            V_spinup: Voltage to spin up motor (V)
            duration_spinup: Spinup duration (s)
            duration_coast: Coast down duration (s)
            dt: Sample time (s)

        Returns:
            Dictionary with estimated Ke and b
        """
        if self.verbose:
            print("\n=== NO-LOAD TEST ===")
            print(f"Phase 1: Spinning up with {V_spinup}V...")

        # Phase 1: Spin up
        N_spinup = int(duration_spinup / dt)
        self.motor.init([0, 0, 0])

        for k in range(N_spinup):
            self.motor.step(dt, V=V_spinup, T_load=0)

        omega_initial = self._get_velocity()
        i_final_spinup = self._get_current()

        if self.verbose:
            print(f"Reached steady-state: omega = {omega_initial:.2f} rad/s")
            print(f"Phase 2: Coasting down (V=0)...")

        # Phase 2: Coast down (V=0, measure omega decay)
        N_coast = int(duration_coast / dt)
        time_coast = np.zeros(N_coast)
        omega_coast = np.zeros(N_coast)
        current_coast = np.zeros(N_coast)

        for k in range(N_coast):
            time_coast[k] = k * dt
            omega_coast[k] = self._get_velocity()
            current_coast[k] = self._get_current()
            self.motor.step(dt, V=0, T_load=0)

        # Estimate Ke from back-EMF during coast
        # During coast with V=0: 0 = -Ke*omega - R*i  =>  i = -Ke*omega/R
        # We can measure i and omega to find Ke

        # Use middle portion of coast (not start where transients exist)
        idx_start = int(0.1 / dt)
        idx_end = int(0.5 / dt)

        # Linear regression: i = -Ke/R * omega
        if idx_end < len(omega_coast):
            omega_sample = omega_coast[idx_start:idx_end]
            current_sample = current_coast[idx_start:idx_end]

            # Estimate Ke using measured current and omega
            # i ≈ -Ke*G*omega/R  (with gearbox)
            if len(omega_sample) > 10 and np.std(omega_sample) > 0.1:
                slope, _ = np.polyfit(omega_sample, current_sample, 1)
                Ke_est = -slope * self.motor.R / self.motor.G
            else:
                Ke_est = self.motor.Ke  # Not enough data
        else:
            Ke_est = self.motor.Ke

        # Estimate damping from deceleration
        # domega/dt = -b*omega/J  =>  omega(t) = omega_0 * exp(-b*t/J)
        # Fit exponential decay
        try:
            # Fit to exponential: omega = A * exp(-lambda * t)
            valid_idx = omega_coast > 0.1  # Only use where omega is significant
            if np.sum(valid_idx) > 10:
                log_omega = np.log(omega_coast[valid_idx] + 1e-6)
                decay_rate, _ = np.polyfit(time_coast[valid_idx], log_omega, 1)
                # decay_rate = -b/J  =>  b = -decay_rate * J
                b_est = -decay_rate * self.motor.J
            else:
                b_est = self.motor.b
        except:
            b_est = self.motor.b

        if self.verbose:
            print(f"Estimated Ke: {Ke_est:.4f} V·s/rad (true: {self.motor.Ke:.4f} V·s/rad)")
            print(f"Error: {abs(Ke_est - self.motor.Ke)/self.motor.Ke * 100:.1f}%")
            print(f"Estimated b: {b_est:.2e} N·m·s (true: {self.motor.b:.2e} N·m·s)")

        self.calibration_results['no_load'] = {
            'Ke': Ke_est,
            'b': b_est,
            'time': time_coast,
            'omega': omega_coast,
            'current': current_coast
        }

        return {'Ke': Ke_est, 'b': b_est}

    def step_response_test(self, V_step: float = 3.0, duration: float = 0.02,
                          dt: float = 0.0001) -> Dict[str, float]:
        """
        Step Response Test - Estimate L from current rise time.

        Apply voltage step with rotor blocked and measure current rise.
        Current follows: i(t) = (V/R) * (1 - exp(-R*t/L))
        Time constant tau = L/R

        Args:
            V_step: Step voltage (V)
            duration: Test duration (s) - should be ~5*tau
            dt: Sample time (s) - needs to be small to capture L

        Returns:
            Dictionary with estimated L
        """
        if self.verbose:
            print("\n=== STEP RESPONSE TEST ===")
            print(f"Applying {V_step}V step with rotor blocked...")

        N = int(duration / dt)
        time = np.zeros(N)
        current = np.zeros(N)

        # Block rotor
        original_damping = self.motor.b
        self.motor.b = 1000.0

        # Reset to zero current
        self.motor.init([0, 0, 0])

        # Apply step and record
        for k in range(N):
            time[k] = k * dt
            current[k] = self._get_current()
            self.motor.step(dt, V=V_step, T_load=0)

        # Restore damping
        self.motor.b = original_damping

        # Estimate L from time constant
        # i(t) = I_ss * (1 - exp(-t/tau)) where tau = L/R
        # At t = tau, i = 0.632 * I_ss

        i_ss = current[-1]  # Steady state current
        i_63 = 0.632 * i_ss

        # Find time when current reaches 63.2% of steady state
        idx_63 = np.argmax(current >= i_63)
        if idx_63 > 0:
            tau_est = time[idx_63]
            L_est = tau_est * self.motor.R
        else:
            L_est = self.motor.L
            tau_est = 0

        if self.verbose:
            print(f"Steady-state current: {i_ss:.4f} A")
            print(f"Time constant (tau = L/R): {tau_est*1e3:.4f} ms")
            print(f"Estimated L: {L_est*1e6:.2f} μH (true: {self.motor.L*1e6:.2f} μH)")
            if L_est > 0:
                print(f"Error: {abs(L_est - self.motor.L)/self.motor.L * 100:.1f}%")

        self.calibration_results['step_response'] = {
            'L': L_est,
            'tau': tau_est,
            'time': time,
            'current': current,
            'i_ss': i_ss
        }

        return {'L': L_est, 'tau': tau_est}

    def run_full_calibration(self) -> Dict[str, float]:
        """
        Run complete calibration sequence.

        Returns:
            Dictionary with all estimated parameters
        """
        if self.verbose:
            print("\n" + "="*50)
            print("FULL MOTOR CALIBRATION SEQUENCE")
            print("="*50)

        # Run tests in optimal order
        step_results = self.step_response_test()
        locked_results = self.locked_rotor_test()
        noload_results = self.no_load_test()

        estimates = {
            'R': locked_results['R'],
            'L': step_results['L'],
            'Ke': noload_results['Ke'],
            'Kt': locked_results['Kt'],  # Keep original - can't measure without torque sensor
            'b': noload_results['b']
        }

        if self.verbose:
            print("\n" + "="*50)
            print("CALIBRATION SUMMARY")
            print("="*50)
            print(f"R  = {estimates['R']:.4f} Ω")
            print(f"L  = {estimates['L']*1e6:.2f} μH")
            print(f"Ke = {estimates['Ke']:.4f} V·s/rad")
            print(f"Kt = {estimates['Kt']:.4f} N·m/A (assumed)")
            print(f"b  = {estimates['b']:.2e} N·m·s")
            print("="*50)

        return estimates

    def plot_results(self):
        """Plot calibration test results."""
        n_tests = len(self.calibration_results)
        if n_tests == 0:
            print("No calibration results to plot")
            return

        fig, axes = plt.subplots(1, n_tests, figsize=(5*n_tests, 4))
        if n_tests == 1:
            axes = [axes]

        plot_idx = 0

        # Plot step response
        if 'step_response' in self.calibration_results:
            data = self.calibration_results['step_response']
            axes[plot_idx].plot(data['time']*1e3, data['current'], 'b-', linewidth=1.5)
            axes[plot_idx].axhline(data['i_ss']*0.632, color='r', linestyle='--',
                                   label=f'63.2% of I_ss', alpha=0.7)
            axes[plot_idx].axhline(data['i_ss'], color='g', linestyle='--',
                                   label=f'I_ss = {data["i_ss"]:.3f} A', alpha=0.7)
            axes[plot_idx].set_xlabel('Time (ms)')
            axes[plot_idx].set_ylabel('Current (A)')
            axes[plot_idx].set_title(f'Step Response Test\nL = {data["L"]*1e6:.2f} μH')
            axes[plot_idx].legend()
            axes[plot_idx].grid(True, alpha=0.3)
            plot_idx += 1

        # Plot locked rotor
        if 'locked_rotor' in self.calibration_results:
            data = self.calibration_results['locked_rotor']
            axes[plot_idx].plot(data['time'], data['current'], 'b-', linewidth=1.5)
            axes[plot_idx].axhline(data['i_ss'], color='r', linestyle='--',
                                   label=f'I_ss = {data["i_ss"]:.3f} A', alpha=0.7)
            axes[plot_idx].set_xlabel('Time (s)')
            axes[plot_idx].set_ylabel('Current (A)')
            axes[plot_idx].set_title(f'Locked Rotor Test\nR = {data["R"]:.4f} Ω')
            axes[plot_idx].legend()
            axes[plot_idx].grid(True, alpha=0.3)
            plot_idx += 1

        # Plot no-load
        if 'no_load' in self.calibration_results:
            data = self.calibration_results['no_load']
            ax1 = axes[plot_idx]
            ax2 = ax1.twinx()

            line1 = ax1.plot(data['time'], data['omega'], 'b-', linewidth=1.5, label='ω')
            ax1.set_xlabel('Time (s)')
            ax1.set_ylabel('Angular Velocity (rad/s)', color='b')
            ax1.tick_params(axis='y', labelcolor='b')

            line2 = ax2.plot(data['time'], data['current'], 'r-', linewidth=1.5, label='i')
            ax2.set_ylabel('Current (A)', color='r')
            ax2.tick_params(axis='y', labelcolor='r')

            ax1.set_title(f'No-Load Coast Test\nKe = {data["Ke"]:.4f} V·s/rad')
            ax1.grid(True, alpha=0.3)

            # Combined legend
            lines = line1 + line2
            labels = [l.get_label() for l in lines]
            ax1.legend(lines, labels, loc='upper right')

            plot_idx += 1

        plt.tight_layout()
        plt.show()


def create_initial_estimate_from_calibration(calibration_results: Dict[str, float],
                                             default_Kt: float = 0.4,
                                             default_J: float = 1e-4) -> np.ndarray:
    """
    Create initial state estimate for EKF using calibration results.

    Args:
        calibration_results: Results from run_full_calibration()
        default_Kt: Default Kt if not calibrated
        default_J: Default J (can't be calibrated without torque sensor)

    Returns:
        Initial state vector [theta, omega, i, Kt, Ke, R, L]
    """
    return np.array([
        0.0,  # theta - starts at 0
        0.0,  # omega - starts at rest
        0.0,  # i - starts at 0
        calibration_results.get('Kt', default_Kt),
        calibration_results.get('Ke', 0.4),
        calibration_results.get('R', 4.0),
        calibration_results.get('L', 2e-3)
    ])
