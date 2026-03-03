# Motor Parameter Estimation - Improvement Techniques

This guide explains various techniques to improve motor parameter estimation accuracy using the implemented tools.

## Problem: Why Parameter Estimation is Challenging

Motor parameter estimation faces several challenges:

1. **Observability Issues**: Some parameters are coupled (e.g., Kt and J only appear as Kt/J in dynamics)
2. **Timescale Separation**: Electrical dynamics (L/R ~ 0.5 ms) are much faster than mechanical (J/b ~ 10 s)
3. **Limited Measurements**: Often only angle (encoder) and current are available
4. **Sensor Noise**: Encoder quantization and current sensor noise corrupt measurements

## Solutions Implemented

### 1. Offline Calibration Tests (`motor_calibration.py`)

Classical motor testing procedures that can be run **before operation** to get accurate initial estimates.

#### A. Step Response Test
**Purpose**: Estimate inductance L

**Procedure**:
1. Block the rotor (prevent rotation)
2. Apply a voltage step
3. Measure current rise time
4. Fit to: `i(t) = (V/R) * (1 - exp(-R*t/L))`
5. Extract time constant τ = L/R

**Advantages**:
- Very accurate for L
- Fast test (~20 ms)
- Only requires current sensor

**Code**:
```python
from motor_calibration import MotorCalibration

calibrator = MotorCalibration(motor)
result = calibrator.step_response_test(V_step=3.0, duration=0.02)
L_estimated = result['L']
```

#### B. Locked Rotor Test
**Purpose**: Estimate resistance R (and validate Kt with torque sensor)

**Procedure**:
1. Block the rotor
2. Apply DC voltage
3. Measure steady-state current
4. Calculate: `R = V / I_ss`

**Advantages**:
- Very accurate for R
- Simple to implement
- Can measure Kt if torque sensor available

**Code**:
```python
result = calibrator.locked_rotor_test(V_test=2.0, duration=0.5)
R_estimated = result['R']
```

#### C. No-Load Test
**Purpose**: Estimate back-EMF constant Ke and friction b

**Procedure**:
1. Spin up motor to steady state
2. Remove voltage (V=0) and let it coast
3. During coast, back-EMF drives current: `i = -Ke*ω/R`
4. Measure ω vs i to extract Ke
5. Measure deceleration rate to extract b

**Advantages**:
- Accurate for Ke
- Gives friction estimate
- Doesn't require blocked rotor

**Code**:
```python
result = calibrator.no_load_test(V_spinup=6.0, duration_coast=2.0)
Ke_estimated = result['Ke']
b_estimated = result['b']
```

#### Complete Calibration Sequence
```python
estimates = calibrator.run_full_calibration()
# Returns: {'R': ..., 'L': ..., 'Ke': ..., 'b': ...}

calibrator.plot_results()  # Visualize all tests
```

**When to Use**:
- Initial setup/commissioning
- After motor replacement
- Periodic re-calibration
- When high accuracy is required

**Typical Accuracy**: 1-5% error

---

### 2. Two-Stage Estimation (`motor_two_stage_estimator.py`)

Separates estimation into two sequential stages to reduce coupling and improve convergence.

#### Stage 1: Electrical Parameters (Fast Dynamics)
**Estimates**: R, L, Ke
**Duration**: First 1-2 seconds
**State**: `[theta, omega, i, R, L, Ke]`

Electrical parameters affect fast current dynamics which are easier to observe. By estimating these first with a nominal Kt, we get accurate electrical model.

#### Stage 2: Mechanical Parameters (Slow Dynamics)
**Estimates**: Kt (with R, L, Ke fixed from Stage 1)
**Duration**: Remaining time
**State**: `[theta, omega, i, Kt]`

With electrical parameters known, Kt can be estimated more accurately from mechanical dynamics without interference.

**Code**:
```python
from motor_two_stage_estimator import TwoStageMotorEstimator

estimator = TwoStageMotorEstimator(
    rotor_inertia=1e-4,
    damping=1e-5,
    ts=0.002,
    stage1_duration=1000  # Switch after 1000 steps (2 seconds)
)

# Initialize with rough guesses
estimator.initialize({
    'R': 4.5, 'L': 2e-3, 'Ke': 0.35, 'Kt': 0.4
})

# Each step automatically uses appropriate stage
for k in range(N):
    result = estimator.step(u, z)
    params = result['parameters']  # Current estimates
    stage = result['stage']         # 1 or 2
```

**When to Use**:
- Online estimation during normal operation
- When offline calibration isn't possible
- Real-time adaptive control

**Typical Accuracy**: 5-15% error (better for electrical params)

---

### 3. Combined Approach (Recommended)

Use calibration to initialize two-stage estimator:

```python
# Step 1: Offline calibration
calibrator = MotorCalibration(motor)
calib_results = calibrator.run_full_calibration()

# Step 2: Initialize estimator with calibration
estimator = TwoStageMotorEstimator(...)
estimator.initialize({
    'R': calib_results['R'],
    'L': calib_results['L'],
    'Ke': calib_results['Ke'],
    'Kt': 0.4  # Will be refined in stage 2
})

# Step 3: Online refinement during operation
for k in range(N):
    result = estimator.step(u, z)
```

**Benefits**:
- Best accuracy (1-3% error)
- Calibration gives excellent starting point
- Online estimation tracks parameter drift
- Robust to changing conditions

---

## Experimental Design Tips

### For Better Calibration:
1. **Thermal equilibrium**: Let motor stabilize at operating temperature
2. **Multiple tests**: Run each test 3-5 times and average
3. **Varied conditions**: Test at different voltages/speeds
4. **Proper blocking**: Use mechanical brake for locked rotor tests

### For Better Online Estimation:
1. **Rich excitation**: Vary voltage with steps, reversals, and sinusoids
2. **Include coasting**: Zero voltage periods help identify back-EMF
3. **Avoid saturation**: Stay within current limits
4. **Sufficient duration**: Allow 5-10 seconds for convergence

### Voltage Profiles

**Good excitation signal**:
```python
def get_voltage(t):
    if t < 1.5:
        return 6.0        # High voltage start
    elif t < 2.0:
        return 0.0        # Coast (observe back-EMF)
    elif t < 3.5:
        return -4.0       # Reverse
    elif t < 4.0:
        return 0.0        # Coast again
    elif t < 6.0:
        return 5.0 * np.sin(2*np.pi*t)  # Sinusoid
    else:
        return 3.0        # Steady
```

**Poor excitation** (avoid):
- Constant voltage entire time
- Only small voltage changes
- No reversals or coasting
- Too short duration

---

## Running the Demos

### Calibration Demo
```bash
# Run offline calibration tests
python motor_calibration_demo.py --mode calibration

# Shows: step response, locked rotor, and no-load tests
# Plots results and prints accuracy
```

### Two-Stage Demo
```bash
# Run two-stage online estimation
python motor_calibration_demo.py --mode two-stage

# Shows convergence in two stages
# Plots parameter evolution over time
```

### Both
```bash
# Run complete demonstration
python motor_calibration_demo.py --mode both
```

---

## Comparison Summary

| Method | Accuracy | Duration | Requires Blocking | When to Use |
|--------|----------|----------|-------------------|-------------|
| Step Response | 1-3% (L) | 20 ms | Yes | Offline setup |
| Locked Rotor | 1-3% (R) | 500 ms | Yes | Offline setup |
| No-Load | 2-5% (Ke, b) | 2 s | No | Offline setup |
| Two-Stage Online | 5-15% | 5-10 s | No | During operation |
| Combined | 1-3% | Initial + runtime | Yes (initial) | Best accuracy |

---

## Parameter-Specific Challenges

### Easy to Estimate:
- **R**: Direct relationship to steady-state current
- **Ke**: Observable from back-EMF during coasting

### Moderate Difficulty:
- **L**: Fast dynamics require high-rate sampling
- **b**: Requires observing deceleration

### Difficult:
- **Kt**: Coupled with J (inertia), requires torque observation
- **J**: Requires known external torque or mechanical tests

---

## Practical Recommendations

**For Arduino/Embedded**:
1. Run calibration once at startup → store in EEPROM
2. Use two-stage estimator for runtime adaptation
3. Generate C++ code with: `estimator.generate_cpp_code()`

**For Desktop/Development**:
1. Use full calibration suite during development
2. Verify with different motors
3. Fine-tune noise matrices Q and R

**For Production**:
1. Calibrate during QA/testing
2. Ship with calibrated parameters
3. Optionally enable runtime estimation for wear compensation

---

## References

Classical motor testing procedures based on:
- IEEE Standard 112: Standard Test Procedure for Polyphase Induction Motors
- DC Motor Parameter Identification Techniques (various papers)
- Kalman Filtering for motor control (Brown & Hwang, etc.)
