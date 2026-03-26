// ============================================================
//  ESTIMATOR TOGGLE — comment/uncomment to switch modes
//  USE_EKF  : Full Extended Kalman Filter (current default)
//  Undefined: Raw Sensor + EMA Differentiator (EKF bypass)
// ============================================================
// #define USE_EKF

// Controller Selection: comment out to use plain LQR
#define USE_LQI

// ============================================================
//  Includes
// ============================================================
#ifdef USE_EKF
  #include "kalman.h"
#else
  #include "simple_estimator.h"
#endif

#include <ESP32RotaryEncoder.h>
#include <Motoron.h>
#include <Wire.h>

// Hardware Settings
MotoronI2C mc1(16);
MotoronI2C mc2(17);
RotaryEncoder motor1Enc(D3, D2);
RotaryEncoder motor2Enc(D4, D5);
RotaryEncoder pendulumEnc(D7, D6);

#define BUTTON_PIN D8

// Serial Tuning Settings
bool tuning_mode = false;
String serialBuffer = "";

// Run state
bool running = false;
bool last_button_state = HIGH;
unsigned long last_debounce_time = 0;
const unsigned long DEBOUNCE_MS = 50;

// Control Settings
const double DT = 0.001; // 2ms loop (625Hz - average step is 15xx micros)

#ifdef USE_EKF
  KalmanFilter kf(DT);
  #define ESTIMATOR kf
#else
  SimpleEstimator estimator;
  #define ESTIMATOR estimator
#endif

unsigned long last_time = 0;
double target_position = 0.0;
int print_counter = 0;

#ifdef USE_LQI
// Integral states [∫x, ∫theta] with anti-windup limits matching simulation
casadi_real integral_states[2] = {0.0, 0.0};
const casadi_real INTEGRAL_LIMIT_X     = 4.0;  // m·s
const casadi_real INTEGRAL_LIMIT_THETA = 0.5;  // rad·s
const casadi_real ANGLE_GATE_RAD       = 0.05; // ∫x only accumulates when |theta| < this
#endif

// State and Control
casadi_real z_meas[2] = {0.0, 0.0}; // [x, theta]
casadi_real u_applied[2] = {0.0, 0.0}; // [V1, V2]

const float max_v = 12;
const float deadband_voltage = 4.5; // Minimum voltage which activates the motors

void stop_running() {
  running = false;
  mc1.coastNow();
  mc2.coastNow();
  u_applied[0] = 0.0; u_applied[1] = 0.0;
#ifdef USE_LQI
  integral_states[0] = 0.0; integral_states[1] = 0.0;
#endif
  Serial.println("Stopped.");
}

void check_button() {
  bool reading = digitalRead(BUTTON_PIN);
  if (reading != last_button_state) {
    if ((millis() - last_debounce_time) >= DEBOUNCE_MS) {
      last_debounce_time = millis();
      // Trigger on falling edge (button pressed, active low)
      if (reading == LOW && last_button_state == HIGH) {
          stop_running();
      }
    }
  }
  last_button_state = reading;
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000); // Fast I2C (400kHz) to strictly prevent loop overrun

  // Motoron Setup
  mc1.reinitialize();
  mc1.disableCrc();
  mc1.clearResetFlag();
  mc1.clearMotorFaultUnconditional();
  mc1.setMaxAcceleration(2, 0);
  mc1.setMaxDeceleration(2, 0);
  mc1.setMaxAcceleration(3, 0);
  mc1.setMaxDeceleration(3, 0);
  mc1.setPwmMode(2, 1); // Sets both 2 and 3
  
  mc2.reinitialize();
  mc2.disableCrc();
  mc2.clearResetFlag();
  mc2.clearMotorFaultUnconditional();
  mc2.setMaxAcceleration(2, 0);
  mc2.setMaxDeceleration(2, 0);
  mc2.setMaxAcceleration(3, 0);
  mc2.setMaxDeceleration(3, 0);
  mc2.setPwmMode(2, 1); // Sets both 2 and 3

  // Encoder Setup
  motor1Enc.setEncoderType(EncoderType::HAS_PULLUP);
  motor1Enc.setBoundaries(-2147483648, 2147483647);
  motor1Enc.begin(false);
  motor2Enc.setEncoderType(EncoderType::HAS_PULLUP);
  motor2Enc.setBoundaries(-2147483648, 2147483647);
  motor2Enc.begin(false);
  pendulumEnc.setEncoderType(EncoderType::HAS_PULLUP);
  pendulumEnc.setBoundaries(-2147483648, 2147483647);
  pendulumEnc.begin(false);

  // ============================================================
  //  LQR / LQI GAIN MATRICES — paste new values from Python here
  //  Format: row-major, [motor1_row ; motor2_row]
  //  State order: [x, x_dot, theta, theta_dot, i1, i2]
  
  //  LQI adds:   [∫x, ∫theta]
  // ============================================================
#ifdef USE_LQI
  // float tuned_k[16] = {
  //   4.293108124192366*1.5,  23.450748534014867*0.4,  -98.4559016776542*7.5*0.9,  -37.996435783104275*6.5*0.9,  0.008818357878338052,  0.008664515365671947,  0.5000000000002721*0,  -0.00800792703270478*20,
  //   4.293108124187244*1.5,  23.449567003789078*0.4,  -98.45574443827701*7.5*0.9, -37.99469329008723*6.5*0.9,   0.008664515365671947,  0.008818357878340082,  0.4999999999997075*0,  -0.0036135211794653234*20
  // };
  // Demoed Mission A
  // float tuned_k[16] = {
  //   4.293108124192366*3,  23.450748534014867*0.35,  -98.4559016776542*7.5*0.9,  -37.996435783104275*6.5*0.9,  0.008818357878338052*0,  0.008664515365671947*0,  0.5000000000002721*0,  -0.00800792703270478*20,
  //   4.293108124187244*3,  23.449567003789078*0.35,  -98.45574443827701*7.5*0.9, -37.99469329008723*6.5*0.9,   0.008664515365671947*0,  0.008818357878340082*0,  0.4999999999997075*0,  -0.0036135211794653234*20
  // };
  float tuned_k[16] = {
    4.293108124192366*3,  23.450748534014867*0.35,  -98.4559016776542*7.5*0.9,  -37.996435783104275*6.5*0.9*0,  0.008818357878338052*0,  0.008664515365671947*0,  0.5000000000002721*0,  -0.00800792703270478*20,
    4.293108124187244*3,  23.449567003789078*0.35,  -98.45574443827701*7.5*0.9, -37.99469329008723*6.5*0.9*0,   0.008664515365671947*0,  0.008818357878340082*0,  0.4999999999997075*0,  -0.0036135211794653234*20
  };
  for (int i = 0; i < 16; i++)
    ESTIMATOR.K_lqi[i] = tuned_k[i];
#else
  // float tuned_k[12] = {
  //   -0.5000000000007356,  -20.45438437904259*0.75,  -85.35007145501126*7.5*0.9,  -32.77126854841501*6.5*0.9,  0.007959677002937612,  0.006421579425116184,
  //   -0.5000000000007547,  -20.454384379042114*0.75, -85.35007145500903*7.5*0.9,  -32.771268548414135*6.5*0.9, 0.006421579425116184,  0.007959677002938224
  // };
  float tuned_k[12] = {
    -4.293108124192366,  -23.450748534014867*0.75,  -98.4559016776542*7.5*0.9,  -37.996435783104275*6.5*0.9,  0.008818357878338052,  0.008664515365671947,
    -4.293108124187244,  -23.449567003789078*0.75,  -98.45574443827701*7.5*0.9, -37.99469329008723*6.5*0.9,   0.008664515365671947,  0.008818357878340082
  };
  for (int i = 0; i < 12; i++)
    ESTIMATOR.K_lqr[i] = tuned_k[i];
#endif

  pinMode(BUTTON_PIN, INPUT_PULLUP);

  // ZERO THE ENCODERS: The unit is now physically upright and at the origin.
  motor1Enc.setEncoderValue(0);
  motor2Enc.setEncoderValue(0);
  pendulumEnc.setEncoderValue(0);

  Serial.println("Pendulum Controller Ready. Press button or send any serial to start.");
#ifdef USE_EKF
  Serial.println("  Mode: EKF");
#else
  Serial.println("  Mode: Raw Sensor + EMA Differentiator");
#endif
#ifdef USE_LQI
  Serial.println("  Controller: LQI");
#else
  Serial.println("  Controller: LQR");
#endif

  while (!Serial.available() && digitalRead(BUTTON_PIN) == HIGH);
  while(Serial.available()) Serial.read();

  last_debounce_time = millis();
  running = true;
}

void loop() {
  if (!running) return;
  
  check_button();
  if(Serial.available()) { 
    
    mc1.setAllSpeeds(0, 0, 0);
    mc2.setAllSpeeds(0, 0, 0);
    running = false;  
    return; }

  unsigned long now = micros();
  if (now - last_time >= (DT * 1000000.0)) {
    last_time = now;

    // 1) Read Sensors
    z_meas[0] = (double)motor1Enc.getEncoderValue() * 0.000780171288; // X position
    z_meas[1] = (double)pendulumEnc.getEncoderValue() / 1000.0 * 6.283185307; // Theta

    // 2) State Estimation
#ifdef USE_EKF
    kf.predict(u_applied);  // EKF predict with last control input
    kf.update(z_meas);      // EKF update with encoder measurements
#else
    estimator.update(z_meas, DT);  // Raw sensors + EMA-filtered derivative
#endif

    // 3) Control (both paths use ESTIMATOR.x_est identically)
    casadi_real u_new[2] = {0.0, 0.0};
#ifdef USE_LQI
    if (abs(ESTIMATOR.x_est[2]) < ANGLE_GATE_RAD)
      integral_states[0] += (ESTIMATOR.x_est[0] - target_position) * DT;
    integral_states[1] += ESTIMATOR.x_est[2] * DT;
    if (integral_states[0] >  INTEGRAL_LIMIT_X)     integral_states[0] =  INTEGRAL_LIMIT_X;
    if (integral_states[0] < -INTEGRAL_LIMIT_X)     integral_states[0] = -INTEGRAL_LIMIT_X;
    if (integral_states[1] >  INTEGRAL_LIMIT_THETA) integral_states[1] =  INTEGRAL_LIMIT_THETA;
    if (integral_states[1] < -INTEGRAL_LIMIT_THETA) integral_states[1] = -INTEGRAL_LIMIT_THETA;
    ESTIMATOR.calculate_lqi(target_position, integral_states, u_new);
#else
    ESTIMATOR.calculate_lqr(target_position, u_new);
#endif

    // Safety check during physical tuning
    if (tuning_mode) {
      u_new[0] = 0.0;
      u_new[1] = 0.0;
    }

    const double control_gain = 1.2;
    u_new[0] *= control_gain;
    u_new[1] *= control_gain;

    u_applied[0] = u_new[0]; u_applied[1] = u_new[1];
  #ifdef USE_LQI
    const double baseline = 1;
    if (u_applied[0] > 0) u_applied[0] += baseline;
    if (u_applied[0] < 0) u_applied[0] -= baseline;
    
    if (u_applied[1] > 0) u_applied[1] += baseline;
    if (u_applied[1] < 0) u_applied[1] -= baseline;
  #else
    const double baseline = 2;
    if (u_applied[0] > 0) u_applied[0] += baseline;
    if (u_applied[0] < 0) u_applied[0] -= baseline;
    
    if (u_applied[1] > 0) u_applied[1] += baseline;
    if (u_applied[1] < 0) u_applied[1] -= baseline;
  #endif
  
    // 4) Apply Control
    // Limit voltage
    for (int i = 0; i < 2; ++i) {
      if (u_applied[i] > max_v)
        u_applied[i] = max_v;
      if (u_applied[i] < -max_v)
        u_applied[i] = -max_v;
    }

    // HARDWARE POLARITY TOGGLE:
    float motor_direction_multiplier = -1; 

    // Send to motoron (Map -12..12V to -800..800 speed command roughly)
    int16_t speed2 = (int16_t)((u_applied[0] / max_v) * 800.0 * motor_direction_multiplier);
    int16_t speed3 = (int16_t)((u_applied[1] / max_v) * 800.0 * motor_direction_multiplier);
    
    mc1.setAllSpeeds(0, speed2, speed3);
    mc2.setAllSpeeds(0, speed2, speed3);

    // Overrun detection
    unsigned long elapsed = micros() - last_time;
    if (elapsed > (unsigned long)(DT * 1000000.0)) {
      Serial.print("OVERRUN ");
      Serial.println(elapsed);
    }

    print_counter++;
    if (print_counter >= 25) {
      Serial.print("STATE ");
      for (int i = 0; i < 6; i++) {
        Serial.print(ESTIMATOR.x_est[i], 4);
        Serial.print(F(" "));
      }
      Serial.print("U ");
      Serial.print(u_applied[0], 2);
      Serial.print(F(" "));
      Serial.print(u_applied[1], 2);
      Serial.print(F(" "));
      Serial.println(pendulumEnc.getEncoderValue());
      print_counter = 0;
    }
  }
}