#include <ESP32RotaryEncoder.h>
#include <Motoron.h>

MotoronI2C mc;
RotaryEncoder motorEnc(D2, D3);
#define CURRENT_SENS_PIN A2

#define TEST_ID 0
// TEST_ID = 0 -> Voltage square wave
// TEST_ID = 1 -> Spin-up voltage

#define CYCLE_TIME 1000
#define MOTOR_ID 1

#if TEST_ID == 0
#define LOW_SPEED 400
#else
#define LOW_SPEED 0
#endif
#define HIGH_SPEED 500

#define MEMORY_CACHE_DURATION_MS 1000
#define MEMORY_CACHE_LEADIN_MS 20
#define MEMORY_CACHE_RECORD_STEP_MS 1
// Trying to log data at 200Hz, I2C might make this not feasible?
// Failure will be seen in logged timesteps being too large, can tweak in that
// case

typedef struct {
  unsigned long t;
  uint32_t current;
  unsigned long encoder;
} MotorState;
#define MEMORY_CACHE_N_ENTRIES                                                 \
  ((int)(MEMORY_CACHE_DURATION_MS / MEMORY_CACHE_RECORD_STEP_MS))
MotorState motorStateCache[MEMORY_CACHE_N_ENTRIES];

const uint16_t currentLimit = 2000; // 2A motor

void clearSerialBuffer() {
  while (Serial.available()) {
    Serial.read(); // Discard each byte
  }
}

void setup() {
  Serial.begin(115200);
  // Wait until Serial opens
  while (!Serial)
    ;

  Wire.begin();
  Wire.setClock(400000UL); // 400kHz I2C

  mc.reinitialize();
  mc.disableCrc();
  mc.disableCommandTimeout();
  mc.clearResetFlag();
  mc.clearMotorFaultUnconditional();

  mc.setMaxAcceleration(MOTOR_ID, 0); // Disable motor acceleration limits
  mc.setMaxDeceleration(MOTOR_ID, 0); //

  motorEnc.setEncoderType(EncoderType::HAS_PULLUP);
  motorEnc.setBoundaries(1, 408, true); // should be 48*34/4 ?
  // motorEnc.onTurned( &encCallback );
  motorEnc.begin(false);

  while (!Serial.available())
    ; // Wait for a user input to start
  clearSerialBuffer();

#if TEST_ID == 0 // Initial spin-up time
  mc.setSpeed(MOTOR_ID, LOW_SPEED);
  delay(1000);
#endif
}

void logCurrent(uint16_t newVoltage) {
  unsigned long start = millis();
  unsigned long current_time = start;

  uint16_t current_reading;

  int i = 0;
  // Make all readings and cache first
  for (unsigned int i = 0; i < MEMORY_CACHE_N_ENTRIES; ++i) {
    current_time = millis();
    // Cache the reading
    motorStateCache[i] = (MotorState){
        current_time, 0,
        motorEnc.getEncoderValue()}; // mc.getCurrentSenseProcessed(1)*units

    if (i == MEMORY_CACHE_LEADIN_MS / MEMORY_CACHE_RECORD_STEP_MS)
      mc.setSpeed(MOTOR_ID, newVoltage);
    delay(std::max(0lu, current_time + MEMORY_CACHE_RECORD_STEP_MS - millis()));
  }

  // Then write to serial after running to avoid bottlenecks
  for (unsigned int i = 0; i < MEMORY_CACHE_N_ENTRIES; ++i) {
    Serial.print(motorStateCache[i].t);
    Serial.print(F(":"));
    Serial.print(motorStateCache[i].current);
    Serial.print(F(","));
    Serial.println(motorStateCache[i].encoder);
  }
}

unsigned int i = 0;
uint8_t motor_state = 0;
void loop() {
  static unsigned long current_time = millis();

  unsigned long new_time = millis();
  if (new_time < current_time + MEMORY_CACHE_RECORD_STEP_MS)
    return;

  current_time = new_time;
  // Cache the reading
  motorStateCache[i] = (MotorState){
      current_time, (uint32_t)analogRead(CURRENT_SENS_PIN),
      motorEnc
          .getEncoderValue()}; //(uint32_t)mc.getCurrentSenseProcessed(1)*units

  if (i == (int)(MEMORY_CACHE_LEADIN_MS / MEMORY_CACHE_RECORD_STEP_MS)) {
    mc.setSpeed(MOTOR_ID, motor_state ? LOW_SPEED : HIGH_SPEED);
    motor_state = !motor_state;
  }

  if (++i == MEMORY_CACHE_N_ENTRIES) {
    i = 0;
    for (unsigned int j = 0; j < MEMORY_CACHE_N_ENTRIES; ++j) {
      Serial.print(motorStateCache[j].t);
      Serial.print(F(":"));
      Serial.print(motorStateCache[j].current);
      Serial.print(F(","));
      Serial.println(motorStateCache[j].encoder);
    }
    current_time += 1000;
  }
}
