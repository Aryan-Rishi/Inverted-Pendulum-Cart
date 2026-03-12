#define CURRENT_SENS_PIN_1 A2
#define CURRENT_SENS_PIN_2 A3
// #define CURRENT_SCALE_1(val) ((casadi_real)val * 0.00172f - 3.61) // TODO: Update with calibration from docs
// #define CURRENT_SCALE_2(val) ((casadi_real)val  * 0.00159f - 3.32) // TODO: Update with calibration from docs

uint8_t state = 0;

double offset1 = 0;
double offset2 = 0;

void setup() {
  // put your setup code here, to run once:

}

void loop() {
  // put your main code here, to run repeatedly:
  if (state == 0) {
    Serial.print(analogRead(CURRENT_SENS_PIN_1) - 2048);
    Serial.print(F(" 0 "));
    Serial.println(analogRead(CURRENT_SENS_PIN_2) - 2048);

    if(Serial.available()) {
      while(Serial.available())
        Serial.read();
      state = 1;
    }
  }

  else if (state == 1) {
    Serial.println("Determining current offsets:");
    double buffer1 = 0;
    double buffer2 = 0;
    const uint16_t samples = 2500;

    for (int i = 0; i < samples; i++) {
      buffer1 += analogRead(CURRENT_SENS_PIN_1);
      buffer2 += analogRead(CURRENT_SENS_PIN_2);
      delay(1);
    }
    offset1 = (double)buffer1 / samples;
    offset2 = (double)buffer2 / samples;
    Serial.print("  Current Sensor Offsets: ");
    Serial.print(offset1);
    Serial.print(F(" "));
    Serial.println(offset2);

    state = 2;
    Serial.println("Connect the board to a known current source");
  }

  else if (state == 2) {

    if(Serial.available()) {
      while(Serial.available())
        Serial.read();
      state = 3;
      Serial.println("\nReading Sensors");
    }
  }

  else if (state == 3) {
    double buffer1 = 0;
    double buffer2 = 0;
    const uint16_t samples = 2500;

    for (int i = 0; i < samples; i++) {
      buffer1 += analogRead(CURRENT_SENS_PIN_1);
      buffer2 += analogRead(CURRENT_SENS_PIN_2);
      delay(1);
    }

    double s1 = (double)buffer1 / samples;
    double s2 = (double)buffer2 / samples;
    Serial.print("  Average Readings: ");
    Serial.print(s1);
    Serial.print(F(" "));
    Serial.println(s2);
    Serial.print("  Delta Readings: ");
    Serial.print(s1 - offset1);
    Serial.print(F(" "));
    Serial.println(s2 - offset2);

    state = 4;
  }
}
