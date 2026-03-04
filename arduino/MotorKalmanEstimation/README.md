# Motor Kalman Parameter Estimation for ESP32 Nano

Real-time motor parameter estimation using Extended Kalman Filter with CasADi-generated C code.

## Hardware Requirements
- ESP32 Nano
- Motoron motor controller (I2C)
- Rotary encoder connected to D2, D3
- Current sensor connected to A2

## What It Does

Estimates motor parameters in real-time:
- **R** (resistance) - electrical parameter
- **L** (inductance) - electrical parameter
- **Ke** (back-EMF constant) - electromechanical coupling
- **Kt** (torque constant) - electromechanical coupling

The filter runs at 1kHz (1ms update rate) and continuously refines parameter estimates.

## Files Structure

```
MotorKalmanEstimation/
├── MotorKalmanEstimation.ino  # Main Arduino sketch
├── ekf_wrapper.h              # Thin C++ wrapper (calls CasADi functions)
├── motor_ekf.cpp              # CasADi-generated EKF functions
├── motor_ekf.h                # CasADi header
├── kalman_info.txt            # Generated code documentation
└── README.md                  # This file
```

**Key improvement**: All matrix operations (prediction, update, Jacobians, etc.) are done by optimized CasADi-generated C++ code. The wrapper is just ~140 lines of simple glue code!

## Setup Instructions

### 1. Calibrate Constants

First, run **MotorCalibration** sketch to get initial parameter estimates, then adjust:

```cpp
// In MotorKalmanEstimation.ino
const float CURRENT_SCALE = 0.01;  // From your calibration
const float ENCODER_CPR = 408.0;   // Your encoder CPR
const float VOLTAGE_TO_SPEED = 800.0 / 12.0;  // Your motor controller
```

### 2. Set Initial Conditions

Use calibration results:

```cpp
float x0[7] = {
  0.0,    // theta
  0.0,    // omega
  0.0,    // i
  4.2,    // R (from calibration)
  2e-3,   // L (from calibration)
  0.35,   // Ke (from calibration)
  0.38    // Kt (initial guess)
};
```

## Usage

1. Upload sketch to ESP32 Nano
2. Open Serial Monitor (115200 baud)
3. Motor will run automatically for 15 seconds with varied excitation
4. Data streams to serial in CSV format
5. Final parameter estimates printed at end

## Output Format

```
time(s),V,theta,i_meas,R,L_uH,Ke,Kt
0.001,6.00,0.0001,0.0234,4.2000,2000.00,0.3500,0.3800
0.002,6.00,0.0003,0.0468,4.1987,2015.34,0.3502,0.3801
...
```

## Excitation Profile

The sketch applies optimized voltage profile to excite all dynamics:
- 0-2s: High voltage (mechanical excitation)
- 2-2.5s: Coast (back-EMF observation)
- 2.5-4s: Reverse
- 4-4.5s: Coast
- 4.5-7s: Square wave (electrical transients)
- 7-9s: Sinusoid
- 9-11s: Constant
- 11-15s: Stop

This profile helps all parameters converge optimally.

## Understanding Results

Expected convergence behavior:

| Parameter | Convergence Quality | Notes |
|-----------|-------------------|-------|
| R | Good (2-5% error) | Converges quickly (~2s) |
| Ke | Good (1-5% error) | Converges quickly (~3s) |
| Kt | Moderate (5-15% error) | Converges slowly (~10s) |
| L | Poor (20-60% error) | May diverge - use calibration value |

**Important**: L is weakly observable (see `MOTOR_CHARACTERIZATION_WORKFLOW.md` for details). Don't expect L to converge well - use calibration value instead.

## Data Analysis

To analyze logged data in Python:

```python
import pandas as pd
import matplotlib.pyplot as plt

# Copy serial output to file 'motor_data.csv'
data = pd.read_csv('motor_data.csv')

plt.figure(figsize=(12, 8))

# Plot R
plt.subplot(2, 2, 1)
plt.plot(data['time(s)'], data['R'])
plt.axhline(4.2, color='r', linestyle='--', label='True')
plt.xlabel('Time (s)')
plt.ylabel('R (Ω)')
plt.legend()
plt.grid(True)

# Plot L
plt.subplot(2, 2, 2)
plt.plot(data['time(s)'], data['L_uH'])
plt.axhline(2000, color='r', linestyle='--', label='True')
plt.xlabel('Time (s)')
plt.ylabel('L (μH)')
plt.legend()
plt.grid(True)

# Plot Ke
plt.subplot(2, 2, 3)
plt.plot(data['time(s)'], data['Ke'])
plt.axhline(0.35, color='r', linestyle='--', label='True')
plt.xlabel('Time (s)')
plt.ylabel('Ke (V·s/rad)')
plt.legend()
plt.grid(True)

# Plot Kt
plt.subplot(2, 2, 4)
plt.plot(data['time(s)'], data['Kt'])
plt.axhline(0.38, color='r', linestyle='--', label='True')
plt.xlabel('Time (s)')
plt.ylabel('Kt (N·m/A)')
plt.legend()
plt.grid(True)

plt.tight_layout()
plt.show()
```

## Saving Parameters

After running, record final estimates and create a parameters file:

```cpp
// my_motor_params.h
#define MOTOR_R  4.1234   // From Kalman
#define MOTOR_L  0.002100  // From calibration (not Kalman!)
#define MOTOR_KE 0.3498   // From Kalman
#define MOTOR_KT 0.3756   // From Kalman
```

Use these in your pendulum control code.

## Next Steps (Hardware Control Workflow)

Once you have attained the final converged estimates for $R$, $L$, $K_e$, and $K_t$ from the Serial Monitor, you are ready to generate the actual **Balancing Controller** for the inverted pendulum.

1) Open `COMP0216-Systems-Engineering/python_modelling/generate_pendulum_ekf_lqr.py`.
2) Locate the system parameter definitions at the top of the file (e.g. `m_R0`, `m_L0`, `m_Ke0`).
3) Replace the default values with the **exact physical numbers** you just characterised.
4) Run the Python script. This will mathematically lock your cart's physical constants into a bespoke C++ CasADi kinematics file.
5) Flash the newly generated `inverted_pendulum_control` sketch to your Arduino to begin balancing!

## Troubleshooting

**Parameters diverge**:
- Check initial conditions are reasonable
- Verify current sensor calibration
- Ensure encoder working correctly
- Try different noise covariance matrices in `ekf_wrapper.h`:
  ```cpp
  float Q_diag[N_STATES] = {
    1e-4,   // theta
    1e-2,   // omega
    1e-2,   // i
    1e-8,   // R (decrease if R diverges)
    1e-10,  // L (decrease - L shouldn't change much)
    1e-9,   // Ke (decrease if Ke diverges)
    1e-8    // Kt (increase if Kt converges too slowly)
  };
  ```

**Compilation errors**:
- Ensure all files are in same directory
- Check ESP32 board support installed
- Verify ESP32RotaryEncoder and Motoron libraries installed

**Slow performance**:
- Matrix operations are intensive
- 1kHz may be too fast for ESP32 Nano
- Try reducing to 500Hz (DT_MS = 2)

**Memory issues**:
- EKF uses ~2-3KB RAM for matrices
- If out of memory, reduce buffer sizes
- Consider using smaller float precision

## Advanced Tuning

### Process Noise (Q)
Controls how much parameters can change per step. Decrease for stable parameters, increase for adaptive tracking.

### Measurement Noise (R)
Should match actual sensor noise:
```cpp
float R_diag[N_MEAS] = {
  0.01 * 0.01,  // theta variance (rad²)
  0.05 * 0.05   // current variance (A²)
};
```

Measure actual sensor noise and adjust accordingly.

### Parameter Constraints

**Easy to adjust** - located in `ekf_wrapper.h` (lines 30-40):
```cpp
// PARAMETER BOUNDS - Adjust these for your motor!
float R_min = 0.1, R_max = 100.0;      // Resistance (Ω)
float L_min = 1e-6, L_max = 1.0;       // Inductance (H)
float Ke_min = 0.01, Ke_max = 10.0;    // Back-EMF (V·s/rad)
float Kt_min = 0.01, Kt_max = 10.0;    // Torque constant (N·m/A)
```

**No need to regenerate CasADi code** - just edit these values directly!

Typical ranges for small DC motors:
- R: 1-20 Ω
- L: 0.1-10 mH (100e-6 to 0.01 H)
- Ke: 0.01-1.0 V·s/rad
- Kt: 0.01-1.0 N·m/A

## Performance Notes

- Update rate: 1kHz (1ms)
- CPU usage: ~40-50% on ESP32 @ 240MHz
- Memory: ~3KB RAM
- Convergence time:
  - R, Ke: 2-5 seconds
  - Kt: 8-12 seconds
  - L: Does not converge reliably

## See Also

- `MotorCalibration/` - Offline calibration tests
- `MOTOR_CHARACTERIZATION_WORKFLOW.md` - Complete workflow guide
- `test_L_observability.py` - Mathematical analysis of L observability
