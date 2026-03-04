/*
 * Motor Calibration - Offline Parameter Identification
 *
 * Performs classical motor tests to identify parameters:
 * 1. Step Response Test - Estimates L (inductance)
 * 2. Locked Rotor Test - Estimates R (resistance)
 * 3. No-Load Test - Estimates Ke (back-EMF constant) and b (damping)
 *
 * Hardware:
 * - ESP32 Nano
 * - Motoron motor controller (I2C)
 * - Rotary encoder (D2, D3)
 * - Current sensor (A2)
 *
 * Usage:
 * 1. Upload sketch
 * 2. Open Serial Monitor (115200 baud)
 * 3. Follow on-screen instructions
 * 4. Record final parameter estimates
 */

#include <ESP32RotaryEncoder.h>
#include <Motoron.h>

// Hardware setup
MotoronI2C mc;
RotaryEncoder motorEnc(D2, D3);
#define CURRENT_SENS_PIN A3
#define MOTOR_ID 2

// Calibration constants - ADJUST THESE
// const float CURRENT_SCALE = 0.01;  // Amps per ADC count - CALIBRATE THIS!
#define CURRENT_SCALING_1(val) ((float)(2048 - val) * 0.00172f)
#define CURRENT_SCALING_2(val) ((float)(2048 - val) * 0.00159f)
const float ENCODER_CPR = 408.0;   // Counts per revolution (48*34/4)
const float VOLTAGE_TO_SPEED = 800.0 / 10.9;  // Motor speed units per volt

// Motor parameters (to be estimated)
float R_est = 0;
float L_est = 0;
float Ke_est = 0;
float b_est = 0;

// Test data buffers
#define MAX_SAMPLES 2000
float time_buffer[MAX_SAMPLES];
float current_buffer[MAX_SAMPLES];
float velocity_buffer[MAX_SAMPLES];
int n_samples = 0;

enum TestState {
  TEST_IDLE,
  TEST_STEP_RESPONSE,
  TEST_LOCKED_ROTOR,
  TEST_NO_LOAD_SPINUP,
  TEST_NO_LOAD_COAST,
  TEST_COMPLETE
};

TestState current_test = TEST_IDLE;
unsigned long test_start_time = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial);

  Wire.begin();
  Wire.setClock(400000UL);  // 400kHz I2C

  // Initialize motor controller
  mc.reinitialize();
  mc.disableCrc();
  mc.disableCommandTimeout();
  mc.clearResetFlag();
  mc.clearMotorFaultUnconditional();
  mc.setMaxAcceleration(MOTOR_ID, 0);
  mc.setMaxDeceleration(MOTOR_ID, 0);

  mc.setBraking(MOTOR_ID, 0);

  // Initialize encoder
  motorEnc.setEncoderType(EncoderType::HAS_PULLUP);
  motorEnc.setBoundaries(1, (long)ENCODER_CPR, true);
  motorEnc.begin(false);

  Serial.println(F("========================================"));
  Serial.println(F("   MOTOR CALIBRATION TEST SUITE"));
  Serial.println(F("========================================"));
  Serial.println();
  Serial.println(F("This will run three tests:"));
  Serial.println(F("  1. Step Response  (~100ms)"));
  Serial.println(F("  2. Locked Rotor   (~500ms)"));
  Serial.println(F("  3. No-Load Test   (~3s)"));
  Serial.println();
  Serial.println(F("IMPORTANT: Ensure motor is free to spin!"));
  Serial.println(F("Press any key to start..."));

  while (!Serial.available());
  while (Serial.available()) Serial.read();  // Clear buffer

  delay(1000);
  startStepResponseTest();
}

void loop() {
  switch (current_test) {
    case TEST_STEP_RESPONSE:
      runStepResponseTest();
      break;

    case TEST_LOCKED_ROTOR:
      runLockedRotorTest();
      break;

    case TEST_NO_LOAD_SPINUP:
      runNoLoadSpinup();
      break;

    case TEST_NO_LOAD_COAST:
      runNoLoadCoast();
      break;

    case TEST_COMPLETE:
      displayResults();
      while(1);  // Stop
      break;

    default:
      break;
  }
}

// ============================================================================
// TEST 1: STEP RESPONSE - Estimate L
// ============================================================================
void startStepResponseTest() {
  Serial.println(F("\n=== STEP RESPONSE TEST ==="));
  Serial.println(F("Applying voltage step to measure L..."));
  Serial.println(F("(Rotor will be held stationary)"));

  // High damping to block rotor
  mc.setSpeed(MOTOR_ID, 0);
  delay(100);

  current_test = TEST_STEP_RESPONSE;
  n_samples = 0;
  test_start_time = millis();
}

void runStepResponseTest() {
  unsigned long t_ms = millis() - test_start_time;
  float t_s = t_ms / 1000.0;
  static bool applied_step = false;

  if (t_ms < 100) {
    // Apply step voltage at t=0
    if (!applied_step) {
      applied_step = true;
      mc.setSpeed(MOTOR_ID, (int16_t)(1.0 * VOLTAGE_TO_SPEED));  // 3V step
    }

    // Sample at 10kHz (0.1ms intervals)
    if (n_samples < MAX_SAMPLES) {
      time_buffer[n_samples] = t_s;
      current_buffer[n_samples] = CURRENT_SCALING_1(analogRead(CURRENT_SENS_PIN));
      n_samples++;
    }

    delayMicroseconds(100);  // 0.1ms sampling
  } else {
    // Stop motor
    mc.setSpeed(MOTOR_ID, 0);

    // Analyze step response
    analyzeStepResponse();

    // Move to next test
    delay(500);
    startLockedRotorTest();
  }
}

void analyzeStepResponse() {
  Serial.print("Number of samples: ");
  Serial.println(n_samples);

  // Find steady-state current (last 10 samples)
  float i_ss = 0;
  for (int i = n_samples - 10; i < n_samples; i++) {
    i_ss += current_buffer[i];
  }
  i_ss /= 10;

  // Find 63.2% rise time (tau = L/R)
  float i_target = 0.632 * i_ss;
  float tau = 0;

  for (int i = 0; i < n_samples; i++) {
    if (current_buffer[i] >= i_target) {
      tau = time_buffer[i];
      break;
    }
  }

  // Estimate L from tau and known V, i_ss
  // V = i_ss * R  =>  R = V / i_ss
  // tau = L / R  =>  L = tau * R
  float V_step = 1.0;
  float R_temp = V_step / i_ss;
  L_est = tau * R_temp;

  Serial.print(F("Steady-state current: "));
  Serial.print(i_ss, 4);
  Serial.println(F(" A"));

  Serial.print(F("Time constant (tau): "));
  Serial.print(tau * 1000, 2);
  Serial.println(F(" ms"));

  Serial.print(F("Estimated L: "));
  Serial.print(L_est * 1e6, 2);
  Serial.println(F(" μH"));
}

// ============================================================================
// TEST 2: LOCKED ROTOR - Estimate R
// ============================================================================
void startLockedRotorTest() {
  Serial.println(F("\n=== LOCKED ROTOR TEST ==="));
  Serial.println(F("Applying DC voltage to measure R..."));
  Serial.println(F("(Rotor held stationary)"));

  current_test = TEST_LOCKED_ROTOR;
  test_start_time = millis();
  n_samples = 0;

  mc.setSpeed(MOTOR_ID, (int16_t)(1.0 * VOLTAGE_TO_SPEED));  // 2V DC
}

void runLockedRotorTest() {
  unsigned long t_ms = millis() - test_start_time;
  float t_s = t_ms / 1000.0;

  if (t_ms < 500) {
    // Sample current
    if (n_samples < MAX_SAMPLES) {  // 1ms sampling
      time_buffer[n_samples] = t_s;
      current_buffer[n_samples] = CURRENT_SCALING_1(analogRead(CURRENT_SENS_PIN));
      n_samples++;
    }

    delay(1);
  } else {
    // Stop motor
    mc.setSpeed(MOTOR_ID, 0);

    // Analyze locked rotor
    analyzeLockedRotor();

    // Move to next test
    delay(500);
    startNoLoadTest();
  }
}

void analyzeLockedRotor() {
  Serial.print("Number of samples: ");
  Serial.println(n_samples);
  // Steady-state current (last 100ms of samples)
  float i_ss = 0;
  int n_avg = min(100, n_samples - 1);

  for (int i = n_samples - n_avg; i < n_samples; i++) {
    i_ss += current_buffer[i];
  }
  i_ss /= n_avg;

  // R = V / i_ss
  float V_applied = 1.0;
  R_est = V_applied / i_ss;

  Serial.print(F("Steady-state current: "));
  Serial.print(i_ss, 4);
  Serial.println(F(" A"));

  Serial.print(F("Estimated R: "));
  Serial.print(R_est, 4);
  Serial.println(F(" Ω"));
}

// ============================================================================
// TEST 3: NO-LOAD TEST - Estimate Ke and b
// ============================================================================
void startNoLoadTest() {
  Serial.println(F("\n=== NO-LOAD TEST ==="));
  Serial.println(F("Phase 1: Spinning up motor..."));

  current_test = TEST_NO_LOAD_SPINUP;
  test_start_time = millis();
  n_samples = 0;

  mc.setSpeed(MOTOR_ID, 800);  // Max V spinup
}

void runNoLoadSpinup() {
  unsigned long t_ms = millis() - test_start_time;

  if (t_ms < 1000) {
    // Just wait for motor to reach steady speed
    delay(10);
  } else {
    Serial.println(F("Phase 2: Coasting down (measuring back-EMF)..."));

    // Stop voltage, let motor coast
    // mc.setSpeed(MOTOR_ID, 0);
    mc.coastNow();

    current_test = TEST_NO_LOAD_COAST;
    test_start_time = millis();
    n_samples = 0;
  }
}

void runNoLoadCoast() {
  unsigned long t_ms = millis() - test_start_time;
  float t_s = t_ms / 1000.0;

  if (t_ms < 2000) {
    // Sample velocity and current during coast
    if (n_samples < MAX_SAMPLES && (int)t_ms % 2 == 0) {  // 2ms sampling
      time_buffer[n_samples] = t_s;

      // Get velocity from encoder (differentiate position)
      static long enc_prev = 0;
      static unsigned long t_prev = 0;
      long enc_now = motorEnc.getEncoderValue();
      unsigned long t_now = millis();

      if (t_now != t_prev) {
        float dt = (t_now - t_prev) / 1000.0;
        float denc = enc_now - enc_prev;
        velocity_buffer[n_samples] = (denc / ENCODER_CPR) * 2 * PI / dt;  // rad/s

        current_buffer[n_samples] = CURRENT_SCALING_1(analogRead(CURRENT_SENS_PIN));

        enc_prev = enc_now;
        t_prev = t_now;
        n_samples++;
      }
    }
  } else {
    // Analyze no-load test
    analyzeNoLoad();

    current_test = TEST_COMPLETE;
  }
}

void analyzeNoLoad() {
  // Estimate Ke from back-EMF
  // During coast with V=0: i = -Ke*omega/R
  // Linear fit of i vs omega gives slope = -Ke/R

  float sum_omega = 0, sum_i = 0, sum_omega_i = 0, sum_omega2 = 0;
  int n_valid = 0;

  Serial.print("Number of samples: ");
  Serial.println(n_samples);
  // Use middle portion of coast (avoid transients)
  int start_idx = 0;
  int end_idx = n_samples / 2;

  for (int i = start_idx; i < end_idx; ++i) {
    //Serial.println(velocity_buffer[i]);
    // Forward moving mean to smooth encoder step discontinuities
    #define N_MOVMEAN 20
    for (int j = i+1; j < i+N_MOVMEAN && j < end_idx; ++j) {
      velocity_buffer[i] += velocity_buffer[j];
    }
    velocity_buffer[i] /= N_MOVMEAN;
    
    if (abs(velocity_buffer[i]) > 1.0) {  // Only use significant velocities
      sum_omega += velocity_buffer[i];
      sum_i += current_buffer[i];
      sum_omega_i += velocity_buffer[i] * current_buffer[i];
      sum_omega2 += velocity_buffer[i] * velocity_buffer[i];
      n_valid++;
    }
  }

  if (n_valid > 10) {
    // Linear regression: i = slope * omega + intercept
    float slope = (n_valid * sum_omega_i - sum_omega * sum_i) /
                  (n_valid * sum_omega2 - sum_omega * sum_omega);

    // Ke = -slope * R
    Ke_est = -slope * R_est;

    // Estimate damping from deceleration
    // domega/dt = -b*omega/J  (exponential decay)
    // Use first and last velocity
    float omega_0 = velocity_buffer[start_idx];
    float omega_f = velocity_buffer[end_idx];
    float t_decay = time_buffer[end_idx] - time_buffer[start_idx];

    if (omega_f > 0 && omega_0 > 0) {
      float decay_rate = log(omega_0 / omega_f) / t_decay;
      float J_assumed = 1e-4;  // Assume typical value
      b_est = decay_rate * J_assumed;
    }

    Serial.print(F("Estimated Ke: "));
    Serial.print(Ke_est, 4);
    Serial.println(F(" V·s/rad"));

    Serial.print(F("Estimated b: "));
    Serial.print(b_est, 5);
    Serial.println(F(" N·m·s"));
  } else {
    Serial.println(F("Warning: Not enough valid data for Ke estimation"));
    Ke_est = 0.35;  // Default guess
    b_est = 1e-5;
  }
}

// ============================================================================
// RESULTS
// ============================================================================
void displayResults() {
  Serial.println();
  Serial.println(F("========================================"));
  Serial.println(F("   CALIBRATION RESULTS"));
  Serial.println(F("========================================"));
  Serial.println();

  Serial.println(F("Estimated Motor Parameters:"));
  Serial.println(F("---------------------------"));

  Serial.print(F("R  = "));
  Serial.print(R_est, 4);
  Serial.println(F(" Ω"));

  Serial.print(F("L  = "));
  Serial.print(L_est * 1e6, 2);
  Serial.println(F(" μH"));

  Serial.print(F("Ke = "));
  Serial.print(Ke_est, 4);
  Serial.println(F(" V·s/rad"));

  Serial.print(F("b  = "));
  Serial.print(b_est, 5);
  Serial.println(F(" N·m·s"));

  Serial.println();
  Serial.println(F("For Kalman filter, use these as initial values:"));
  Serial.print(F("  float x0[7] = {0, 0, 0, "));
  Serial.print(R_est, 4);
  Serial.print(F(", "));
  Serial.print(L_est, 6);
  Serial.print(F(", "));
  Serial.print(Ke_est, 4);
  Serial.println(F(", 0.38};"));

  Serial.println();
  Serial.println(F("========================================"));
  Serial.println(F("Calibration Complete!"));
  Serial.println(F("========================================"));
}
