#include "kalman.h"
#include <ESP32RotaryEncoder.h>
#include <Motoron.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>

// Hardware Settings
MotoronI2C mc;
RotaryEncoder motorEnc(D2, D3);
#define CURRENT_SENS_PIN A2
#define CURRENT_SCALE 1.0 // TODO: Update with calibration from docs

// Network Settings
const char *ssid = "edwin_hotspot";
const char *password = "edwin_hotspot";
WiFiUDP udp;
const int localPort = 8888;
char packetBuffer[255];

// Control Settings
const double DT = 0.005; // 5ms loop (200Hz)
KalmanFilter kf(DT);
unsigned long last_time = 0;
double target_position = 0.0;

// State and Control
casadi_real z_meas[2] = {0.0, 0.0}; // [theta, x] ? Note: check order in CasADi
                                    // generator. Generator uses [x, theta] !
casadi_real u_applied[2] = {0.0, 0.0}; // [V1, V2]

void setup_wifi() {
  Serial.print("Connecting to WiFi");
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi Connected.");
  Serial.print("IP: ");
  Serial.println(WiFi.localIP());
  udp.begin(localPort);
}

void parse_udp() {
  int packetSize = udp.parsePacket();
  if (packetSize) {
    int len = udp.read(packetBuffer, 255);
    if (len > 0)
      packetBuffer[len] = 0;

    String cmd = String(packetBuffer);
    cmd.trim();

    if (cmd.startsWith("MISSION ")) {
      char type = cmd.charAt(8);
      if (type == 'A' || type == 'B')
        target_position = 0.0;
      else if (type == 'C')
        target_position = 2.0;
      Serial.print("Executing Mission: ");
      Serial.println(type);
    }
    // Command format: "K k1 k2 k3 k4 k5 k6" (for 1 motor, or 12 for 2 motors)
    // We parse up to 12 floats for K_lqr
    if (cmd.startsWith("K ")) {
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
      Serial.println("Updated LQR K Matrix via UDP.");
    } else if (cmd.startsWith("TARGET ")) {
      target_position = cmd.substring(7).toFloat();
    }
    // EKF tuning commands can be added here
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin();

  // Motoron Setup
  mc.reinitialize();
  mc.disableCrc();
  mc.clearResetFlag();
  mc.setMaxAcceleration(1, 200);
  mc.setMaxDeceleration(1, 200);

  // Encoder Setup
  motorEnc.begin();
  motorEnc.setup([] { motorEnc.readEncoder_ISR(); });

  setup_wifi();

  // Set default optimal tuned LQR K Matrix
  float tuned_k[12] = {-4.88835152e-05, -6.19864177e-03, -2.12743013e-02,
                       -5.35500955e-03, 1.81066721e-05,  2.05487022e-05,
                       -1.69799076e-01, -2.15311651e+01, -7.38971746e+01,
                       -1.86008495e+01, 6.24605649e-02,  7.17572556e-02};
  for (int i = 0; i < 12; i++)
    kf.K_lqr[i] = tuned_k[i];

  Serial.println("Pendulum Controller Ready.");
}

void loop() {
  parse_udp();

  unsigned long now = micros();
  if (now - last_time >= (DT * 1000000.0)) {
    last_time = now;

    // 1) Read Sensors
    // Assuming encoder gives angle or position. Need to map correctly to
    // mechanics. For now, mock conversion.
    long enc_count = motorEnc.getCount();
    z_meas[0] = (float)enc_count * 0.001; // Mock: x position
    z_meas[1] = 0.0; // Mock: theta (would come from IMU or second encoder)

    // 2) Kalman Filter
    kf.predict(u_applied); // Uses last u
    kf.update(z_meas);

    // 3) LQR Control
    casadi_real u_new[2] = {0.0, 0.0};
    kf.calculate_lqr(target_position, u_new);

    // 4) Apply Control
    // Limit voltage
    float max_v = 12.0;
    for (int i = 0; i < 2; i++) {
      if (u_new[i] > max_v)
        u_new[i] = max_v;
      if (u_new[i] < -max_v)
        u_new[i] = -max_v;
    }

    u_applied[0] = u_new[0];
    u_applied[1] = u_new[1];

    // Send to motoron (Map -12..12V to -800..800 speed command roughly)
    int16_t speed = (int16_t)((u_applied[0] / 12.0) * 800.0);
    mc.setSpeed(1, speed);

    // Optional: UDP Telemetry streaming back to laptop
    /*
    udp.beginPacket(udp.remoteIP(), udp.remotePort());
    udp.print("STATE ");
    for(int i=0; i<6; i++) { udp.print(kf.x_est[i]); udp.print(" "); }
    udp.print(" U "); udp.print(u_applied[0]);
    udp.endPacket();
    */
  }
}