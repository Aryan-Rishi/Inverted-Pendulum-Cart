#include "kalman.h"
#include <ESP32RotaryEncoder.h>
#include <Motoron.h>
#include <Wire.h>

// Hardware Settings
MotoronI2C mc1(16);
MotoronI2C mc2(17);
RotaryEncoder motor1Enc(D3, D2);
RotaryEncoder motor2Enc(D4, D5);
// #define CURRENT_SENS_PIN_1 A2
// #define CURRENT_SENS_PIN_2 A3
// #define CURRENT_SCALE_1(val) (((casadi_real)val - 2046.20) * -0.001530378) // TODO: Update with calibration from docs
// #define CURRENT_SCALE_2(val) (((casadi_real)val - 2047.46) * 0.001817274) // TODO: Update with calibration from docs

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

// Controller Selection: comment out to use plain LQR
#define USE_LQI

// Control Settings
const double DT = 0.0016; // 2ms loop (625Hz - average step is 15xx micros)
KalmanFilter kf(DT);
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
casadi_real z_meas[2] = {0.0, 0.0}; // [theta, x] ? Note: check order in CasADi
                                    // generator. Generator uses [x, theta] !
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

#ifdef USE_LQI
  // LQI K matrix (2x8): augmented state [x, x_dot, theta, theta_dot, i1, i2, ∫x, ∫theta]
//   float tuned_k[16] = {-4.293108124192366,-23.450748534014867*0.5,-98.4559016776542*20,-37.996435783104275,0.008818357878338052,0.008664515365671947,-0.5000000000002721*25,-0.00800792703270478*10,
// -4.293108124187244,-23.449567003789078*0.5,-98.45574443827701*20,-37.99469329008723,0.008664515365671947,0.008818357878340082,-0.4999999999997075*25,-0.0036135211794653234*10};
  float tuned_k[16] = {-4.293108124192366,-23.450748534014867*0.5,-98.4559016776542*20,-37.996435783104275,0.008818357878338052,0.008664515365671947,-0.5000000000002721*10,-0.00800792703270478*15,
-4.293108124187244,-23.449567003789078*0.5,-98.45574443827701*20,-37.99469329008723,0.008664515365671947,0.008818357878340082,-0.4999999999997075*10,-0.0036135211794653234*15};
  for (int i = 0; i < 16; i++)
    kf.K_lqi[i] = tuned_k[i];
#else
  // LQR K matrix (2x6): state [x, x_dot, theta, theta_dot, i1, i2]
  float tuned_k[12] = {-0.5000000000007356,-20.45438437904259*0.5,-85.35007145501126*15,-32.77126854841501,0.007959677002937612,0.006421579425116184,
-0.5000000000007547,-20.454384379042114*0.5,-85.35007145500903*15,-32.771268548414135,0.006421579425116184,0.007959677002938224};
  for (int i = 0; i < 12; i++)
    kf.K_lqr[i] = tuned_k[i];
#endif

  pinMode(BUTTON_PIN, INPUT_PULLUP);

  // ZERO THE ENCODERS: The unit is now physically upright and at the origin.
  motor1Enc.setEncoderValue(0);
  motor2Enc.setEncoderValue(0);
  pendulumEnc.setEncoderValue(0);

  Serial.println("Pendulum Controller Ready. Press button or send any serial to start.");
  while (!Serial.available() && digitalRead(BUTTON_PIN) == HIGH);
  
    // 1) Read Sensors
    // z_meas[0] = (double)motor1Enc.getEncoderValue() * 0.000780171288; //5.3899874e-4; // X position (only front encoder)
    // z_meas[1] = (double)pendulumEnc.getEncoderValue() / 1000.0 * 6.283185307; // Theta

    // // 2) Kalman Filter
    // kf.predict(u_applied); // Uses last u
    // kf.update(z_meas);

    // delay(DT*1e3);

  last_debounce_time = millis();
  running = true;
}

void loop() {
  check_button();

  if (!running) return;

  unsigned long now = micros();
  if (now - last_time >= (DT * 1000000.0)) {
    last_time = now;

    // 1) Read Sensors
    z_meas[0] = (double)motor1Enc.getEncoderValue() * 0.000780171288; //5.3899874e-4; // X position (only front encoder)
    z_meas[1] = (double)pendulumEnc.getEncoderValue() / 1000.0 * 6.283185307; // Theta

    // 2) Kalman Filter
    kf.predict(u_applied); // Uses last u
    kf.update(z_meas);

    // 3) Control
    casadi_real u_new[2] = {0.0, 0.0};
#ifdef USE_LQI
    // if(abs(u_applied[0]) < deadband_voltage || abs(u_applied[1]) < deadband_voltage) {
      if (abs(kf.x_est[2]) < ANGLE_GATE_RAD)  // only correct position when pendulum is near vertical
        integral_states[0] += (kf.x_est[0] - target_position) * DT;
      integral_states[1] += kf.x_est[2] * DT;
      if (integral_states[0] >  INTEGRAL_LIMIT_X)     integral_states[0] =  INTEGRAL_LIMIT_X;
      if (integral_states[0] < -INTEGRAL_LIMIT_X)     integral_states[0] = -INTEGRAL_LIMIT_X;
      if (integral_states[1] >  INTEGRAL_LIMIT_THETA) integral_states[1] =  INTEGRAL_LIMIT_THETA;
      if (integral_states[1] < -INTEGRAL_LIMIT_THETA) integral_states[1] = -INTEGRAL_LIMIT_THETA;
    // }
    kf.calculate_lqi(target_position, integral_states, u_new);
#else
    kf.calculate_lqr(target_position, u_new);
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
    const double baseline = 3.0;
    if (u_applied[0] > 0) u_applied[0] += baseline;
    if (u_applied[0] < 0) u_applied[0] -= baseline;
    
    if (u_applied[1] > 0) u_applied[1] += baseline;
    if (u_applied[1] < 0) u_applied[1] -= baseline;
  #else
    const double baseline = 0;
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
    // If the cart constantly runs away from the falling pendulum (positive feedback / always drifting one direction), 
    // change this multiplier from 1.0 to -1.0. 
    // If wheels still spin opposite to each other, add a minus sign to ONLY ONE of the speeds below.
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

    // Live Serial Telemetry streaming back to the laptop
    // print_counter++;
    // if (print_counter >= 4) {
    //   Serial.print("STATE ");
    //   for (int i = 0; i < 6; i++) {
    //     Serial.print(kf.x_est[i], 4);
    //     Serial.print(F(" "));
    //   }
    //   Serial.print("U ");
    //   Serial.print(u_applied[0], 2);
    //   Serial.print(F(" "));
    //   Serial.print(u_applied[1], 2);
    //   Serial.print(F(" "));
    //   Serial.println(pendulumEnc.getEncoderValue());
    //   print_counter = 0;
    // }
  }
}