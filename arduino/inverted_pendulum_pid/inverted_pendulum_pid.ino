#include <ESP32RotaryEncoder.h>
#include <Motoron.h>
#include <Wire.h>
#include "kalman.h"

// PID Class
class PID {
public:
    float kp, ki, kd;
    float setpoint;
    float min_out, max_out;
    float integral;
    float last_error;
    float integral_limit;

    PID(float kp, float ki, float kd, float min_out, float max_out, float integral_limit)
        : kp(kp), ki(ki), kd(kd), setpoint(0), min_out(min_out), max_out(max_out), 
          integral(0), last_error(0), integral_limit(integral_limit) {}

    float compute(float input, float dt) {
        float error = setpoint - input;
        integral += error * dt;
        
        // Anti-windup
        if (integral > integral_limit) integral = integral_limit;
        if (integral < -integral_limit) integral = -integral_limit;

        float derivative = (error - last_error) / dt;
        last_error = error;

        float output = (kp * error) + (ki * integral) + (kd * derivative);
        
        if (output > max_out) output = max_out;
        if (output < min_out) output = min_out;

        return output;
    }

    void reset() {
        integral = 0;
        last_error = 0;
    }
};

// Hardware Settings
MotoronI2C mc;
RotaryEncoder motor1Enc(D3, D2);
RotaryEncoder motor2Enc(D4, D5);
RotaryEncoder pendulumEnc(D7, D6);
#define BUTTON_PIN D8

// Control Settings
const float DT = 0.005; // 5ms loop (200Hz) - matches EKF requirements
KalmanFilter kf(DT);
unsigned long last_time = 0;
float target_position = 0.0;
int print_counter = 0;

// PID Controllers
// Inner Loop: Angle (Balance) -> Output is Motor Voltage
// Gains hardcoded for stability, removed Serial adjustment to reduce latency
PID anglePID(65.0, 0.0, 4.5, -12.0, 12.0, 10.0);
// Outer Loop: Position -> Output is Target Angle
PID posPID(1.2, 0.0, 0.4, -0.4, 0.4, 0.1); 

// Run state
bool running = false;
bool last_button_state = HIGH;
unsigned long last_debounce_time = 0;
const unsigned long DEBOUNCE_MS = 50;

const float max_v = 12.0;
casadi_real z_meas[2] = {0.0, 0.0};
casadi_real u_applied[2] = {0.0, 0.0};

void stop_running() {
    running = false;
    mc.coastNow();
    u_applied[0] = 0.0; u_applied[1] = 0.0;
    anglePID.reset();
    posPID.reset();
    Serial.println("Stopped.");
}

void check_button() {
    bool reading = digitalRead(BUTTON_PIN);
    if (reading != last_button_state) {
        if ((millis() - last_debounce_time) >= DEBOUNCE_MS) {
            last_debounce_time = millis();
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
    Wire.setClock(400000);

    mc.reinitialize();
    mc.disableCrc();
    mc.clearResetFlag();
    mc.clearMotorFaultUnconditional();
    mc.setMaxAcceleration(2, 0); mc.setMaxDeceleration(2, 0);
    mc.setMaxAcceleration(3, 0); mc.setMaxDeceleration(3, 0);

    motor1Enc.setEncoderType(EncoderType::HAS_PULLUP);
    motor1Enc.setBoundaries(-2147483648, 2147483647);
    motor1Enc.begin(false);
    pendulumEnc.setEncoderType(EncoderType::HAS_PULLUP);
    pendulumEnc.setBoundaries(-2147483648, 2147483647);
    pendulumEnc.begin(false);

    pinMode(BUTTON_PIN, INPUT_PULLUP);

    Serial.println("EKF-PID Pendulum Ready. Press button to start.");
    while (digitalRead(BUTTON_PIN) == HIGH);
    
    motor1Enc.setEncoderValue(0);
    pendulumEnc.setEncoderValue(0);
    last_debounce_time = millis();
    running = true;
    Serial.println("Balancing Started.");
}

void loop() {
    check_button();
    if (!running) return;

    unsigned long now = micros();
    if (now - last_time >= (DT * 1000000.0)) {
        last_time = now;

        // 1) Read Sensors
        z_meas[0] = (double)motor1Enc.getEncoderValue() * 5.3899874e-4; // X position
        z_meas[1] = (double)pendulumEnc.getEncoderValue() / 1000.0 * 6.283185307; // Theta

        // 2) Kalman Filter Prediction & Update
        kf.predict(u_applied);
        kf.update(z_meas);

        // 3) Control Strategy using Filtered States
        // kf.x_est: [x, x_dot, theta, theta_dot, i1, i2]
        float x_filtered = kf.x_est[0];
        float theta_filtered = kf.x_est[2];

        // Outer Loop: Position Control
        posPID.setpoint = target_position;
        float angle_target = posPID.compute(x_filtered, DT);

        // Inner Loop: Balance Control
        anglePID.setpoint = angle_target;
        float u_out = anglePID.compute(theta_filtered, DT);

        // Safety: Disable if tilted too far (> 45 degrees)
        if (abs(theta_filtered) > 0.8) {
            stop_running();
            return;
        }

        // Apply Polarity
        float direction = -1.0; 
        int16_t speed = (int16_t)((u_out / max_v) * 800.0 * direction);
        
        mc.setSpeed(2, speed);
        mc.setSpeed(3, speed);

        // Record applied voltage for next EKF predict step
        u_applied[0] = u_out; u_applied[1] = u_out;

        // Efficient Telemetry (Only every 10 loops)
        print_counter++;
        if (print_counter >= 10) {
            print_motoron_diagnostics();
            Serial.print("STATE_F "); // Filtered
            Serial.print(x_filtered, 4); Serial.print(" ");
            Serial.print(kf.x_est[1], 4); Serial.print(" ");
            Serial.print(theta_filtered, 4); Serial.print(" ");
            Serial.print(kf.x_est[3], 4); Serial.print(" ");
            Serial.print("STATE_R "); // Raw
            Serial.print(z_meas[0], 4); Serial.print(" ");
            Serial.print(z_meas[1], 4); Serial.print(" ");
            Serial.print("U ");
            Serial.println(u_out, 2);
            print_counter = 0;
        }
    }
}
