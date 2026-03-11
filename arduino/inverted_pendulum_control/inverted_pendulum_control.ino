#include "kalman.h"
#include <ESP32RotaryEncoder.h>
#include <Motoron.h>
#include <Wire.h>

// Hardware Settings
MotoronI2C mc;
RotaryEncoder motor1Enc(D3, D2);
RotaryEncoder motor2Enc(D4, D5);
#define CURRENT_SENS_PIN_1 A2
#define CURRENT_SENS_PIN_2 A3
#define CURRENT_SCALE_1(val) (((casadi_real)val - 2046.20) * -0.001530378) // TODO: Update with calibration from docs
#define CURRENT_SCALE_2(val) (((casadi_real)val - 2047.46) * 0.001817274) // TODO: Update with calibration from docs

RotaryEncoder pendulumEnc(D7, D6);

// Serial Tuning Settings
bool tuning_mode = false;
String serialBuffer = "";

// Control Settings
const double DT = 0.005; // 5ms loop (200Hz)
KalmanFilter kf(DT);
unsigned long last_time = 0;
double target_position = 0.0;
int print_counter = 0;

// State and Control
casadi_real z_meas[4] = {0.0, 0.0, 0.0, 0.0}; // [theta, x] ? Note: check order in CasADi
                                    // generator. Generator uses [x, theta] !
casadi_real u_applied[2] = {0.0, 0.0}; // [V1, V2]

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
  Wire.setClock(400000); // Fast I2C (400kHz) to strictly prevent 5ms loop overrun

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

  // Network initialisation removed due to ADC2 conflict  // Set default optimal
  // tuned LQR K Matrix
  float tuned_k[12] = {-4.88835152e-05, -6.19864177e-03, -2.12743013e-02,
                       -5.35500955e-03, 1.81066721e-05,  2.05487022e-05,
                       -1.69799076e-01, -2.15311651e+01, -7.38971746e+01,
                       -1.86008495e+01, 6.24605649e-02,  7.17572556e-02};
  for (int i = 0; i < 12; i++)
    kf.K_lqr[i] = tuned_k[i];

  Serial.println("Pendulum Controller Ready.");
  while (!Serial.available());
}

void loop() {
  parse_serial(); // CRITICAL: NEVER comment this out. If the RX buffer fills up, FreeRTOS will freeze the chip!

  unsigned long now = micros();
  if (now - last_time >= (DT * 1000000.0)) {
    last_time = now;

    // 1) Read Sensors
    z_meas[0] = (double)motor1Enc.getEncoderValue() * 5.3899874e-4; // Mock: x position
    
    z_meas[1] = (double)pendulumEnc.getEncoderValue() / 1000.0 * 6.283185307; // Mock: theta (would come from IMU or second encoder)
    
    z_meas[2] = CURRENT_SCALE_1(analogRead(CURRENT_SENS_PIN_1));
    z_meas[3] = CURRENT_SCALE_2(analogRead(CURRENT_SENS_PIN_2));

    // 2) Kalman Filter
    kf.predict(u_applied); // Uses last u
    kf.update(z_meas);

    // 3) LQR Control
    casadi_real u_new[2] = {0.0, 0.0};
    kf.calculate_lqr(target_position, u_new);

    // Safety check during physical tuning
    if (tuning_mode) {
      u_new[0] = 0.0;
      u_new[1] = 0.0;
    }

    // 4) Apply Control
    // Limit voltage
    float max_v = 10.9;
    for (int i = 0; i < 2; i++) {
      if (u_new[i] > max_v)
        u_new[i] = max_v;
      if (u_new[i] < -max_v)
        u_new[i] = -max_v;
    }

    u_applied[0] = u_new[0]; u_applied[1] = u_new[1];

    // Symmetrically distribute the LQR requested voltages across both wheels
    // Because tuned_k generates 0V for u_applied[0] and Vmax for u_applied[1],
    // failing to average them literally leaves Motor 2 disconnected.
    casadi_real v_opt = (u_applied[0] + u_applied[1]) / 2.0;

    // HARDWARE POLARITY TOGGLE:
    // If the cart constantly runs away from the falling pendulum (positive feedback / always drifting one direction), 
    // change this multiplier from 1.0 to -1.0. 
    // If wheels still spin opposite to each other, add a minus sign to ONLY ONE of the speeds below.
    float motor_direction_multiplier = -1.0; 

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