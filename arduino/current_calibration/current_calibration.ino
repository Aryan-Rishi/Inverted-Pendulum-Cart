#define CURRENT_SENS_PIN_1 A2
#define CURRENT_SENS_PIN_2 A3
#define CURRENT_SCALE_1 0.00172f
#define CURRENT_SCALE_2 0.00159f

double buffer1 = 0;
double buffer2 = 0;

#define SAMPLES 100

void setup() {
  // put your setup code here, to run once:
}

void loop() {
  // put your main code here, to run repeatedly:
  static uint counter = 0;

  buffer1 += analogRead(CURRENT_SENS_PIN_1) * CURRENT_SCALE_1;
  buffer2 += analogRead(CURRENT_SENS_PIN_2) * CURRENT_SCALE_2;

  if (counter++ == SAMPLES) {
    buffer1 /= SAMPLES;
    buffer2 /= SAMPLES;

    Serial.print("Zero points: ");
    Serial.print(buffer1);
    Serial.print(" ");
    Serial.println(buffer2);
    while(1);
  }
}
