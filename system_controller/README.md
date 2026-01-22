# System Controllers

This directory contains the Python controller implementations. They are designed to interface with the Cart-Pole simulation.

## Contents

*   **`lqr_controller.py`**: A Linear Quadratic Regulator (LQR) utilising optimal gains calculated via the Algebraic Riccati Equation. It provides guaranteed stability for the linearised system.
*   **`pid_controller.py`**: A Proportional-Integral-Derivative (PID) controller tuned via Relay Auto-Tuning (Ziegler-Nichols method). It is effective for single-input control tasks.
*   **`mpc_controller.py`**: A Model Predictive Controller (MPC) utilising a Receding Horizon Strategy anchored by an LQR Terminal Cost. It offers high-performance tracking and stability.
*   **`pole_placement_controller.py`**: A controller using gains derived from Pole Placement, allowing for specific desired closed-loop eigenvalues.