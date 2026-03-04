#include "kalman.h"
#include <ESP32RotaryEncoder.h>
#include <Motoron.h>
#include <Wire.h>

// Hardware Settings
MotoronI2C mc;
RotaryEncoder motorEnc(D2, D3);
#define CURRENT_SENS_PIN A2
#define CURRENT