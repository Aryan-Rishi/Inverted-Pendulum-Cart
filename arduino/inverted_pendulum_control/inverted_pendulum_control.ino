#include "kalman.h"
#include <ESP32RotaryEncoder.h>
#include <Motoron.h>
#include <Wire.h>

// Hardware Settings
MotoronI2C mc;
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
const double DT = 0.002; // 2ms loop (500Hz)
KalmanFilter kf(DT);
unsigned long last_time = 0;
double target_position = 0.0;
int print_counter = 0;

#ifdef USE_LQI
// Integral states [∫x, ∫theta] with anti-windup limits matching simulation
casadi_real integral_states[2] = {0.0, 0.0};
const casadi_real INTEGRAL_LIMIT_X     = 5.0;  // m·s
const casadi_real INTEGRAL_LIMIT_THETA = 2.0;  // rad·s
#endif

// State and Control
casadi_real z_meas[2] = {0.0, 0.0}; // [theta, x] ? Note: check order in CasADi
                                    // generator. Generator uses [x, theta] !
casadi_real u_applied[2] = {0.0, 0.0}; // [V1, V2]

const float max_v = 12;
const float deadband_voltage = 0.25; // Minimum voltage which activates the motors

void stop_running() {
  running = false;
  mc.coastNow();
  u_applied[0] = 0.0; u_applied[1] = 0.0;
#ifdef USE_LQI
  integral_states[0] = 0.0; integral_states[1] = 0.0;
#endif
  Serial.println("Stopped.");
}

void check_button() {
  bool reading = digitalRead(BUTTON_PIN);
  if (reading != last_button_state) {
    last_debounce_time = millis();
  }
  if ((millis() - last_debounce_time) >= DEBOUNCE_MS) {
    // Trigger on falling edge (button pressed, active low)
    if (reading == LOW && last_button_state == HIGH) {
        stop_running();
    }
  }
  last_button_state = reading;
}

void parse_serial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialBuffer.length() == 0)
        continue;
      String cmd = serialBuffer;
      serialBuffer = "";
      cmd.trim();

      if (cmd == "TUNE ON") {
        tuning_mode = true;
        Serial.println("Entering Tuning Mode. Motors Disabled.");
      } else if (cmd == "TUNE OFF") {
        tuning_mode = false;
        Serial.println("Exiting Tuning Mode. Balancing Active.");
      } else if (cmd.startsWith("MISSION ")) {
        char type = cmd.charAt(8);
        if (type == 'A' || type == 'B')
          target_position = 0.0;
        else if (type == 'C')
          target_position = 2.0;
        Serial.print("Executing Mission: ");
        Serial.println(type);
      } else if (cmd.startsWith("K ")) {
        int idx = 2;
        for (int i = 0; i < 12; i++) {
          if (idx >= cmd.length())
            break;
          int next_space = cmd.indexOf(' ', idx);
          if (next_space == -1)
            next_space = cmd.length();
          float val = cmd.substring(idx, next_space).toFloat();
          kf.K_lqr[i] = val;
          idx = next_space + 1;
        }
        Serial.println("Updated LQR K Matrix via Serial.");
      } else if (cmd.startsWith("TARGET ")) {
        target_position = cmd.substring(7).toFloat();
        Serial.print("Target set to: ");
        Serial.println(target_position);
      }
    } else {
      serialBuffer += c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  Wire.setClock(400000); // Fast I2C (400kHz) to strictly prevent loop overrun

  // Motoron Setup
  mc.reinitialize();
  mc.disableCrc();
  mc.clearResetFlag();
  mc.clearMotorFaultUnconditional();
  mc.setMaxAcceleration(2, 0);
  mc.setMaxDeceleration(2, 0);
  mc.setMaxAcceleration(3, 0);
  mc.setMaxDeceleration(3, 0);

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
  float tuned_k[16] = {-2.61966701e+00, -1.59778473e+01, -6.33525917e+01, -1.59225589e+01,
                        9.53859612e-02,  1.89127422e-02, -2.73861279e-01, -1.03913345e-03,
                       -2.61966701e+00, -1.59778483e+01, -6.33525920e+01, -1.59225596e+01,
                        1.89127422e-02,  9.53859612e-02, -2.73861279e-01, -1.02941933e-03};
  for (int i = 0; i < 16; i++)
    kf.K_lqi[i] = tuned_k[i];
#else
  // LQR K matrix (2x6): state [x, x_dot, theta, theta_dot, i1, i2]
  float tuned_k[12] = {-1.41421356e+00, -1.52115365e+01, -6.08750668e+01,
                       -1.52966808e+01,  9.50298671e-02,  1.85566481e-02,
                       -1.41421356e+00, -1.52115365e+01, -6.08750668e+01,
                       -1.52966808e+01,  1.85566481e-02,  9.50298671e-02};
  for (int i = 0; i < 12; i++)
    kf.K_lqr[i] = tuned_k[i];
#endif

  pinMode(BUTTON_PIN, INPUT_PULLUP);

  Serial.println("Pendulum Controller Ready. Press button or send any serial to start.");
  while (!Serial.available() && digitalRead(BUTTON_PIN) == HIGH);
  running = true;
}

void loop() {
  parse_serial(); // CRITICAL: NEVER comment this out. If the RX buffer fills up, FreeRTOS will freeze the chip!
  check_button();

  if (!running) return;

  unsigned long now = micros();
  if (now - last_time >= (DT * 1000000.0)) {
    last_time = now;

    // 1) Read Sensors
    z_meas[0] = (double)motor1Enc.getEncoderValue() * 5.3899874e-4; // X position (only front encoder)
    z_meas[1] = (double)pendulumEnc.getEncoderValue() / 1000.0 * 6.283185307; // Theta

    // 2) Kalman Filter
    kf.predict(u_applied); // Uses last u
    kf.update(z_meas);

    // 3) Control
    casadi_real u_new[2] = {0.0, 0.0};
#ifdef USE_LQI
    if(abs(u_applied[0]) < deadband_voltage || abs(u_applied[1]) < deadband_voltage) {
      integral_states[0] += (kf.x_est[0] - target_position) * DT;
      integral_states[1] += kf.x_est[2] * DT;
      if (integral_states[0] >  INTEGRAL_LIMIT_X)     integral_states[0] =  INTEGRAL_LIMIT_X;
      if (integral_states[0] < -INTEGRAL_LIMIT_X)     integral_states[0] = -INTEGRAL_LIMIT_X;
      if (integral_states[1] >  INTEGRAL_LIMIT_THETA) integral_states[1] =  INTEGRAL_LIMIT_THETA;
      if (integral_states[1] < -INTEGRAL_LIMIT_THETA) integral_states[1] = -INTEGRAL_LIMIT_THETA;
    }
    kf.calculate_lqi(target_position, integral_states, u_new);
#else
    kf.calculate_lqr(target_position, u_new);
#endif

    // Safety check during physical tuning
    if (tuning_mode) {
      u_new[0] = 0.0;
      u_new[1] = 0.0;
    }

    // 4) Apply Control
    // Limit voltage
    for (int i = 0; i < 2; i++) {
      if (u_new[i] > max_v)
        u_new[i] = max_v;
      if (u_new[i] < -max_v)
        u_new[i] = -max_v;
    }

    u_applied[0] = u_new[0]; u_applied[1] = u_new[1];

    // Symmetrically distribute the LQR requested voltages across both wheels
    // This helps smooth out small asymmetries but is no longer strictly necessary
    casadi_real v_opt = (u_applied[0] + u_applied[1]) / 2.0;

    // HARDWARE POLARITY TOGGLE:
    // If the cart constantly runs away from the falling pendulum (positive feedback / always drifting one direction), 
    // change this multiplier from 1.0 to -1.0. 
    // If wheels still spin opposite to each other, add a minus sign to ONLY ONE of the speeds below.
    float motor_direction_multiplier = -2; 

    // Send to motoron (Map -12..12V to -800..800 speed command roughly)
    int16_t speed2 = (int16_t)((v_opt / max_v) * 800.0 * motor_direction_multiplier);
    int16_t speed3 = (int16_t)((v_opt / max_v) * 800.0 * motor_direction_multiplier);
    

    if (kf.x_est[4] < -3.5 || kf.x_est[5] < -3.5) {
      mc.coastNow(); // Safety - current sensors are erroneous (implies no 10.9V pouwer)
    }
    else {
      mc.setSpeed(2, speed2);
      mc.setSpeed(3, speed3); // Drive the two physical wheels on the cart
    }

    // Overrun detection
    unsigned long elapsed = micros() - last_time;
    if (elapsed > (unsigned long)(DT * 1000000.0)) {
      Serial.print("OVERRUN ");
      Serial.println(elapsed);
    }

    // Live Serial Telemetry streaming back to the laptop
    print_counter++;
    if (print_counter >= 4) {
      Serial.print("STATE ");
      for (int i = 0; i < 6; i++) {
        Serial.print(kf.x_est[i], 4);
        Serial.print(" ");
      }
      Serial.print("U ");
      Serial.println(u_applied[0], 2);
      print_counter = 0;
    }
  }
}