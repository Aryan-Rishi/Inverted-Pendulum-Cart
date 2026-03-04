# System Controllers

This directory contains the Python controller implementations designed to interface with the Cart-Pole simulation.

## Contents

*   **`lqr_controller.py`**: A Linear Quadratic Regulator (LQR). Stability guaranteed for linearized systems.
*   **`pid_controller.py`**: A PID controller tuned via Relay Auto-Tuning. Simple and effective.
*   **`mpc_controller.py`**: A Model Predictive Controller (MPC) using Receding Horizon Control. High performance but computationally expensive.
*   **`pole_placement_controller.py`**: A controller using Pole Placement for specific closed-loop eigenvalues.

## Tuning Methodology

Each controller was tuned using a specific strategy to ensure stability and performance for the nonlinear Cart-Pole system.

### 1. LQR (Linear Quadratic Regulator)
*   **Method**: Analytical Solution (Algebraic Riccati Equation).
*   **Weights**: 
    *   State Penalty $Q = \text{diag}([1.0, 1.0, 1.0, 1.0])$ (Balanced penalty on position, velocity, angle, angular velocity).
    *   Control Penalty $R = [1.0]$ (Standard effort penalty).
*   **Result**: The optimal gain matrix $K$ was calculated offline and hardcoded: `K = [-1.0000, -2.3065, -31.4900, -8.1096]`. This provides guaranteed local stability near the upright equilibrium.

### 2. PID (Proportional-Integral-Derivative)
*   **Method**: **Relay Auto-Tuning** (Ziegler-Nichols). 
    *   A relay feedback loop (Square wave input based on error sign) was used to induce sustained oscillations in the Angle loop.
    *   The Ultimate Gain ($K_u$) and Ultimate Period ($T_u$) were measured from these oscillations.
    *   Ziegler-Nichols heuristics were applied to derive $K_p, K_i, K_d$.
*   **Gains**: $K_p \approx -103$, $K_i \approx -484$, $K_d \approx -5.5$.

### 3. Pole Placement
*   **Method**: Ackermann's Formula.
*   **Target Poles**: All four closed-loop poles were placed at **-1.0** (`[-1, -1, -1, -1]`).
*   **Rationale**: Placing poles at -1.0 ensures a non-oscillatory, critically damped response with a natural frequency of approx 1 rad/s. This is a conservative "slow and steady" approach compared to the aggressive LQR behaviour.
*   **Result**: `K = [-0.4657, -1.3782, -24.7795, -6.5860]`.

### 4. MPC (Model Predictive Control)
*   **Method**: Receding Horizon Control with LQR Terminal Cost.
*   **Horizon**: $N=20$ steps with $\Delta t_{pred} = 0.05s$ (Prediction horizon of 1.0s).
*   **Cost Function**:
    *   Weighted Stage Cost: $J = \sum (x^T Q x + u^T R u) + x_N^T P x_N$.
    *   **Weights**: Strong penalty on Angle ($Q_{angle}=10.0$) to prioritize upright stability. Lower penalty on Velocity/Position ($0.1$).
    *   **Terminal Cost ($P$)**: Calculated dynamically using the Continuous ARE to ensure the finite horizon problem approximates the infinite horizon LQR (stability anchor).
*   **Solver**: `scipy.optimize.minimize` (SLSQP) with bounding constraints on force ($\pm 10N$).

## Performance Analysis
The following metrics were gathered under **identical test conditions**:
*   **Mission**: A (Disturbance Rejection)
*   **Disturbances**: 100N Impulse at t=0.01s, -1Nm Torque at t=5s.
*   **Simulation Step**: 0.002s (500Hz)

### Comparative Results

| Metric | PID | LQR | Pole Placement | MPC (N=20) |
| :--- | :---: | :---: | :---: | :---: |
| **Peak Angle Deviation** | **1.07°** | 1.27° | 1.61° | 1.46° |
| **Avg Compute Time** | **0.000 ms** | 0.002 ms | 0.002 ms | 4.319 ms |
| **Max Compute Time** | 0.002 ms | 0.017 ms | 0.162 ms | 10.75 ms |
| **Real-Time Feasibility** | ✅ Excellent | ✅ Excellent | ✅ Excellent | ⚠️ Borderline |

### Analysis

1.  **Robustness (Disturbance Rejection)**:
    *   **PID** surprisingly achieved the lowest peak deviation (1.07°), demonstrating the effectiveness of the Relay Auto-Tuning method for this specific setup.
    *   **LQR** (1.27°) and **MPC** (1.46°) followed closely, offering very stable responses.
    *   **Pole Placement** (1.61°) had the largest deviation, suggesting the chosen poles might be slightly less aggressive than the optimal LQR weights.

2.  **Computational Cost**:
    *   **LQR, PID, Pole Placement**: These are essentially instant matrix multiplications ($\mathcal{O}(1)$), taking negligible time ($< 2 \mu s$). They are suitable for microcontrollers running at >10kHz.
    *   **MPC**: This controller solves an optimisation problem (SLSQP) at every step. It averages **4.3ms** per step. Since the simulation timestep is **2ms** (500Hz), strictly speaking, the Python implementation of MPC is **too slow for real-time** use at this frequency (requires $<2ms$).
        *   *Optimisation*: For real deployment, MPC would need C++ implementation to reach sub-millisecond times.

### Performance Plots

#### LQR Controller
![LQR Behaviour](../outputs/behaviour_LQRController.png)
![LQR Performance](../outputs/performance_LQRController.png)

#### PID Controller
![PID Behaviour](../outputs/behaviour_PIDController.png)
![PID Performance](../outputs/performance_PIDController.png)

#### MPC Controller
![MPC Behaviour](../outputs/behaviour_MPCController.png)
![MPC Performance](../outputs/performance_MPCController.png)

#### Pole Placement Controller
![Pole Placement Behaviour](../outputs/behaviour_PolePlacementController.png)
![Pole Placement Performance](../outputs/performance_PolePlacementController.png)