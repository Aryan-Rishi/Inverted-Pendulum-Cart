/*
 * Motor Parameter Estimation using Extended Kalman Filter
 *
 * Hardware:
 * - ESP32 Nano
 * - Motoron motor controller (I2C)
 * - Rotary encoder (D2, D3)
 * - Current sensor (A2)
 *
 * Estimates motor parameters: R, L, Ke, Kt in real-time
 */

#include "ekf_wrapper.h"
#include <ESP32RotaryEncoder.h>
#include <Motoron.h>

// Hardware setup
MotoronI2C mc;
RotaryEncoder motorEnc(D2, D3);
#define CURRENT_SENS_PIN A2
#define MOTOR_ID 1

// Calibration constants - ADJUST THESE FOR YOUR SETUP
const float CURRENT_SCALE = 0.01; // Amps per ADC count - CALIBRATE THIS
const float ENCODER_CPR = 408.0;  // Counts per revolution (48*34/4)
const float VOLTAGE_TO_SPEED = 800.0 / 12.0; // Motor speed units per volt

// Motor physical constants
const float J = 1e-4; // Rotor inertia (kg·m²)
const float b = 1e-5; // Damping (N·m·s)
const float G = 1.0;  // Gearbox ratio

// EKF instance
MotorEKF ekf(J, b, G);

// Timing
unsigned long lastUpdate = 0;
const unsigned long DT_MS = 1; // 1ms update rate (1kHz)
const float DT_S = DT_MS / 1000.0;

// State tracking
float theta_prev = 0;
unsigned long encoder_prev = 0;

// Voltage excitation profile
float getExcitationVoltage(float t) {
  // Designed to excite both electrical and mechanical dynamics
  if (t < 2.0) {
    return 6.0; // High voltage start
  } else if (t < 2.5) {
    return 0.0; // Coast (observe back-EMF)
  } else if (t < 4.0) {
    return -5.0; // Reverse
  } else if (t < 4.5) {
    return 0.0; // Coast again
  } else if (t < 7.0) {
    // Square wave for electrical excitation
    return (sin(2 * PI * 2 * t) > 0) ? 4.0 : -4.0;
  } else if (t < 9.0) {
    return 5.0 * sin(2 * PI * 0.5 * t); // Sinusoid
  } else if (t < 11.0) {
    return 3.0;
  } else {
    return 0.0; // Stop
  }
}

void setup() {
  Serial.begin(115200);
  while (!Serial)
    ;

  Wire.begin();
  Wire.setClock(400000UL); // 400kHz I2C

  // Initialize motor controller
  mc.reinitialize();
  mc.disableCrc();
  mc.disableCommandTimeout();
  mc.clearResetFlag();
  mc.clearMotorFaultUnconditional();
  mc.setMaxAcceleration(MOTOR_ID, 0); // No acceleration limits
  mc.setMaxDeceleration(MOTOR_ID, 0);

  // Initialize encoder
  motorEnc.setEncoderType(EncoderType::HAS_PULLUP);
  motorEnc.setBoundaries(1, (long)ENCODER_CPR, true);
  motorEnc.begin(false);

  // Initialize EKF with rough parameter guesses
  float x0[7] = {
      0.0,  // theta
      0.0,  // omega
      0.0,  // i
      4.0,  // R (guess)
      2e-3, // L (guess)
      0.35, // Ke (guess)
      0.38  // Kt (guess)
  };

  float P0_diag[7] = {
      0.01,  // theta uncertainty
      0.1,   // omega uncertainty
      0.1,   // i uncertainty
      0.1,   // R uncertainty
      1e-7,  // L uncertainty
      0.001, // Ke uncertainty
      0.001  // Kt uncertainty
  };

  ekf.initialize(x0, P0_diag);

  Serial.println(F("Motor Parameter Estimator Ready"));
  Serial.println(F("Starting in 2 seconds..."));
  Serial.println();
  Serial.println(F("Format: time(s),V,theta,i_meas,R,L_uH,Ke,Kt"));

  delay(2000);

  lastUpdate = millis();
  encoder_prev = motorEnc.getEncoderValue();
}

void loop() {
  static int step = 0;
  unsigned long now = millis();

  if (now - lastUpdate >= DT_MS) {
    float t = now / 1000.0; // Time in seconds

    // Get excitation voltage
    float V_cmd = getExcitationVoltage(t);
    int16_t speed_cmd = (int16_t)(V_cmd * VOLTAGE_TO_SPEED);
    mc.setSpeed(MOTOR_ID, speed_cmd);

    // Read sensors
    uint32_t encoder_raw = motorEnc.getEncoderValue();
    uint32_t current_adc = analogRead(CURRENT_SENS_PIN);

    // Convert to physical units
    float theta = (encoder_raw / ENCODER_CPR) * 2 * PI; // Radians
    float i_meas = current_adc * CURRENT_SCALE;         // Amps

    // Handle encoder wraparound
    if (encoder_raw < encoder_prev &&
        (encoder_prev - encoder_raw) > ENCODER_CPR / 2) {
      theta += 2 * PI;
    } else if (encoder_raw > encoder_prev &&
               (encoder_raw - encoder_prev) > ENCODER_CPR / 2) {
      theta -= 2 * PI;
    }

    // EKF prediction and update
    float u[2] = {V_cmd, 0.0};    // [V, T_load]
    float z[2] = {theta, i_meas}; // Measurements

    ekf.step(u, z, DT_S);

    // Get parameter estimates
    float R = ekf.getState(3);
    float L = ekf.getState(4);
    float Ke = ekf.getState(5);
    float Kt = ekf.getState(6);

    // Log to Serial (can import to Python for analysis)
    if (step++ % 100 == 0) { // Only bother logging at 10Hz
      Serial.print(t, 3);
      Serial.print(F(","));
      Serial.print(V_cmd, 2);
      Serial.print(F(","));
      Serial.print(theta, 4);
      Serial.print(F(","));
      Serial.print(i_meas, 4);
      Serial.print(F(","));
      Serial.print(R, 4);
      Serial.print(F(","));
      Serial.print(L * 1e6, 2); // Convert to μH
      Serial.print(F(","));
      Serial.print(Ke, 4);
      Serial.print(F(","));
      Serial.println(Kt, 4);
    }

    // Update for next iteration
    theta_prev = theta;
    encoder_prev = encoder_raw;
    lastUpdate = now;

    // Stop after 15 seconds
    if (t > 15.0) {
      mc.setSpeed(MOTOR_ID, 0);
      Serial.println();
      Serial.println(F("=== FINAL PARAMETER ESTIMATES ==="));
      Serial.print(F("R  = "));
      Serial.print(R, 4);
      Serial.println(F(" Ω"));
      Serial.print(F("L  = "));
      Serial.print(L * 1e6, 2);
      Serial.println(F(" μH"));
      Serial.print(F("Ke = "));
      Serial.print(Ke, 4);
      Serial.println(F(" V·s/rad"));
      Serial.print(F("Kt = "));
      Serial.print(Kt, 4);
      Serial.println(F(" N·m/A"));
      Serial.println();
      while (1)
        ; // Stop
    }
  }
}
