# Inverted Pendulum - EKF-PID Version

This directory contains a refined PID-based balance and position controller that integrates an Extended Kalman Filter (EKF) for optimal state estimation.

## Improvements
- **Latency Reduction**: Successfully removed all Serial parsing logic. Tuning is now hardcoded to prevent loop jitter and ensure a strict 200Hz execution.
- **Accuracy Enhancement**: Integrated the EKF (`KalmanFilter`) to estimate $x$, $\dot{x}$, $\theta$, and $\dot{\theta}$ from raw encoder counts. This provides smoother control and better rejection of sensor noise.
- **Cascade Architecture**: Uses a nested-loop PID structure:
    - **Outer Loop (Position)**: Tracks cart setpoints using filtered position $x$.
    - **Inner Loop (Balance)**: Maintains target tilt using filtered angle $\theta$.

## Operation
1. **Flash**: Compile and flash `inverted_pendulum_pid.ino` to the ESP32.
2. **Start**: Place the cart on the track, hold the pendulum upright, and press the physical button (`D8`).
3. **Safety**: The system will automatically cut torque if the angle exceeds ~45 degrees. Press the button again at any time to stop.

## Note on Tuning
Gains are now hardcoded in the sketch to maximise performance. To adjust them, modify the `anglePID` and `posPID` initialisations:
```cpp
PID anglePID(65.0, 0.0, 4.5, -12.0, 12.0, 10.0);
PID posPID(1.2, 0.0, 0.4, -0.4, 0.4, 0.1);
```
