# Motor Calibration for ESP32 Nano

Offline motor parameter identification using classical tests.

## Hardware Requirements
- ESP32 Nano
- Motoron motor controller (I2C)
- Rotary encoder connected to D2, D3
- Current sensor connected to A2
- Motor must be **free to spin**

## Tests Performed

### 1. Step Response Test (~100ms)
- **Estimates**: L (inductance)
- **Method**: Apply voltage step, measure current rise time (rotor stays nearly stationary due to inertia and brief test duration)
- **Accuracy**: ±5-30% (depends on current sensor noise and sampling rate)

### 2. Locked Rotor Test (~500ms)
- **Estimates**: R (resistance)
- **Method**: Apply DC voltage, measure steady-state current (rotor stays nearly stationary due to brief test duration)
- **Accuracy**: ±1-5%

### 3. No-Load Test (~3s)
- **Estimates**: Ke (back-EMF constant), b (damping)
- **Method**: Spin up motor, coast down while measuring velocity decay
- **Accuracy**: Ke ±1-5%, b ±10-30%

## Setup Instructions

1. **Calibrate Current Sensor**:
   ```cpp
   const float CURRENT_SCALE = 0.01;  // Amps per ADC count
   ```
   - Measure known current with multimeter
   - Read ADC value
   - Calculate: `CURRENT_SCALE = actual_current / adc_reading`

2. **Set Encoder Parameters**:
   ```cpp
   const float ENCODER_CPR = 408.0;  // Your encoder CPR
   ```

3. **Set Voltage Conversion**:
   ```cpp
   const float VOLTAGE_TO_SPEED = 800.0 / 12.0;
   ```
   - Depends on your motor controller mapping

## Usage

1. Upload sketch to ESP32 Nano
2. Open Serial Monitor (115200 baud)
3. **Ensure motor is free to spin!** (No mechanical blocking needed - tests 1 and 2 are brief enough that the rotor won't accelerate significantly due to inertia)
4. Press any key to start
5. Wait for all tests to complete (~4 seconds)
6. Record parameter estimates from serial output

## Example Output

```
========================================
   MOTOR CALIBRATION TEST SUITE
========================================

=== STEP RESPONSE TEST ===
Steady-state current: 0.7143 A
Time constant (tau): 0.50 ms
Estimated L: 2100.00 μH

=== LOCKED ROTOR TEST ===
Steady-state current: 0.4762 A
Estimated R: 4.2001 Ω

=== NO-LOAD TEST ===
Estimated Ke: 0.3500 V·s/rad
Estimated b: 1.00e-05 N·m·s

========================================
   CALIBRATION RESULTS
========================================
R  = 4.2001 Ω
L  = 2100.00 μH
Ke = 0.3500 V·s/rad
b  = 1.00e-05 N·m·s

For Kalman filter, use these as initial values:
  float x0[7] = {0, 0, 0, 4.2001, 0.002100, 0.3500, 0.38};

========================================
Calibration Complete!
========================================
```

## Using Results

Copy the `x0[7]` values into the MotorKalmanEstimation sketch:

```cpp
float x0[7] = {
  0.0,      // theta
  0.0,      // omega
  0.0,      // i
  4.2001,   // R (from calibration)
  0.002100, // L (from calibration)
  0.3500,   // Ke (from calibration)
  0.38      // Kt (initial guess - will be estimated by Kalman)
};
```

## Troubleshooting

**Current readings are zero**:
- Check CURRENT_SCALE calibration
- Verify current sensor wiring
- Check A2 pin connection

**Motor doesn't spin in no-load test**:
- Increase spinup voltage
- Check motor controller connection
- Verify motor isn't mechanically stuck

**L estimate seems wrong (>5000 μH or <500 μH)**:
- Current sensor noise is too high
- Sampling rate not fast enough
- Accept calibration value (±30% error normal)

**Ke estimate is zero**:
- Motor didn't reach sufficient speed
- Increase spinup duration or voltage
- Check velocity calculation from encoder

## Notes

- L is hardest to measure accurately due to fast time constant (~0.5ms)
- Current sensor noise significantly impacts L estimate
- R and Ke are typically very accurate (1-5% error)
- Run test multiple times and average for best results
- Record ambient temperature (parameters drift with temp)
