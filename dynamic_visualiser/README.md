# Dynamic Visualiser - Interactive Controls

This directory contains an interactive visualiser for the cart-pendulum system with real-time parameter control.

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
Toggle sensor characteristics:
- **Inactive** - Ideal sensor with no resolution constraints
- **Active** - Realistic encoder with stepped readings (2π/2000 resolution)

### Observer Active (Checkbox)
- Enable/disable the Extended Kalman Filter observer
- Automatically resets the estimator when activated

### Sliders
- **Target Position** (-1.0 to 3.0) - Desired cart position
- **Disturbance Torque** (0.0 to 10.0) - Applied disturbance torque to pendulum
- **Disturbance Force** (0.0 to 20.0) - Applied disturbance force to cart

### Reset System (Button)
- Resets the system state to initial conditions [0, 0, 0, 0]
- Clears all history data
- Resets the observer

### Click Interaction
Click anywhere on the animation to apply disturbances:
- **Click position (left/right)**: Determines direction of applied force/torque
- **Click position (top/bottom)**:
  - **Top** (y > 0.1): Applies torque to the pendulum
  - **Bottom** (y ≤ 0.1): Applies force to the cart
- **Mouse button**:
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

## Notes

- Changes to controller, sensor, and parameters take effect immediately
- The observer should be enabled when using the active sensor for better state estimation
- Use the Reset button to start a fresh simulation with current parameter settings
