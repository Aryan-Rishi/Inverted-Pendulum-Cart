# Dynamic Visualiser - Interactive Controls

This directory contains an interactive visualiser for the cart-pendulum system with real-time parameter control, used for general tuning and testing.

## Files

- `main.py` - Original visualiser (non-interactive)
- `main_interactive.py` - **Interactive visualiser with UI controls**

## Running the Interactive Visualiser

```bash
cd dynamic_visualiser
python main_interactive.py
```

## Interactive Controls

The interactive visualiser provides real-time control over the following parameters:

### Controller Selection (Radio Buttons)
Choose between different control algorithms:
- **LQR** - Linear Quadratic Regulator
- **PID** - Proportional-Integral-Derivative Controller
- **MPC** - Model Predictive Controller
- **Pole Placement** - Pole Placement Controller

### Angle Sensor (Radio Buttons)
Toggle pendulum sensor characteristics:
- **Inactive** - Ideal sensor with no resolution constraints
- **Active** - Realistic encoder with stepped readings (2π/2000 resolution)

### Observer Active (Checkbox)
- Enable/disable the Extended Kalman Filter observer
- Automatically resets the estimator when activated

### Sliders
- **Target Position** (-1.0 to 3.0) - Desired cart position
- **Disturbance Torque** (0.0 to 10.0) - Applied disturbance torque to pendulum
- **Disturbance Force** (0.0 to 20.0) - Applied disturbance force to cart

### Reset Buttons
- **Reset System** - Resets the system state to initial conditions [0, 0, 0, 0], clears all history data, and resets the observer
- **Reset Controller** - Reinitializes the current controller with the current slider values (useful after adjusting parameters)

### Controller Parameters (Dynamic Sliders)

The visualiser includes controller-specific parameter sliders that automatically show/hide based on the selected controller:

#### LQR Controller Parameters
- **Q[pos]** (0.1-10.0) - Position state penalty
- **Q[vel]** (0.1-10.0) - Velocity state penalty
- **Q[ang]** (0.1-50.0) - Angle state penalty
- **Q[ang_vel]** (0.1-10.0) - Angular velocity state penalty
- **R** (0.01-5.0) - Control effort penalty

The LQR gain matrix K is automatically recalculated when parameters change.

#### PID Controller Parameters
- **Kp** (-200 to 0) - Proportional gain
- **Ki** (-1000 to 0) - Integral gain
- **Kd** (-20 to 0) - Derivative gain

Changing PID parameters resets the integral error and previous error.

#### MPC Controller Parameters
- **Horizon** (5-50) - Prediction horizon (number of steps)
- **Max Force** (5-50) - Maximum control force constraint
- **Q[pos]** (0.1-10.0) - Position state penalty
- **Q[vel]** (0.01-1.0) - Velocity state penalty
- **Q[ang]** (1.0-50.0) - Angle state penalty
- **Q[ang_vel]** (0.01-1.0) - Angular velocity state penalty
- **R** (0.01-1.0) - Control effort penalty

The MPC terminal cost matrix P is automatically recalculated when Q or R change.

#### Pole Placement Controller Parameters
- **Pole 0** (-10 to -0.1) - First desired pole location
- **Pole 1** (-10 to -0.1) - Second desired pole location
- **Pole 2** (-10 to -0.1) - Third desired pole location
- **Pole 3** (-10 to -0.1) - Fourth desired pole location

The controller gain matrix K is automatically recalculated when pole locations change.

### Click Interaction
Click anywhere on the animation to apply disturbances:
- **Click position (left/right of axes)**: Determines direction of applied force/torque
- **Click position (top/bottom)**:
  - **Top** (y > 0.1): Applies torque to the pendulum
  - **Bottom** (y ≤ 0.1): Applies force to the cart
- **Mouse button (pendulum torque only)**:
  - **Left-click**: Normal disturbance (uses slider values)
  - **Right-click**: Large disturbance (4x slider values)

## Layout

The visualiser window is divided into:
- **Left side (2/3)**: Animation of the cart-pendulum system
- **Right side (1/3)**: Control panel with all interactive widgets
- **Bottom**: Sliders for numeric parameters

## Post-Simulation Plots

After closing the animation window, two plots will be displayed showing:
1. **Position and velocity** (x, x_dot) - estimated vs actual
2. **Angle and angular velocity** (theta, theta_dot) - estimated vs actual

These plots help analyze the system behavior and observer performance.

## Important Notes

- **Controller switching**: When you switch controllers, the system automatically resets to ensure a clean state
- **Parameter changes**: Controller parameters update when you **release the slider** (not during dragging)
  - This prevents expensive recalculations during dragging and maintains smooth animation
  - LQR, MPC, and Pole Placement recalculate their gain matrices on release
  - PID resets its integral/derivative terms when parameters change
- **Observer usage**: The observer should be enabled when using the active sensor for better state estimation
- **State-dependent controllers**: Some controllers (especially MPC) maintain internal state, so use "Reset Controller" if behavior seems inconsistent
