// MAX30102 example: heart rate, SpO2 and die temperature
// Uses the SparkFun MAX3010x library (works with the MAX30102).
//
// Wiring (Uno): VIN -> 5V, GND -> GND, SCL -> A5, SDA -> A4
// Move the chip's sliders to change the heart rate, SpO2 and finger.

#include <Wire.h>
#include "MAX30105.h"     // SparkFun MAX3010x library
#include "heartRate.h"    // checkForBeat()

MAX30105 sensor;

// heart rate: average of the last 4 beats
const byte RATE_SIZE = 4;
byte rates[RATE_SIZE];
byte rateSpot = 0;
long lastBeat = 0;
int beatAvg = 0;

// SpO2: ratio of ratios over a 3 s window (300 samples at 100 Hz)
const int WINDOW = 300;
int n = 0;
uint32_t redMin, redMax, irMin, irMax;
float redSum, irSum;

void resetWindow() {
  n = 0;
  redMin = irMin = 0x3FFFF; redMax = irMax = 0;
  redSum = irSum = 0;
}

void setup() {
  Serial.begin(115200);
  if (!sensor.begin(Wire, I2C_SPEED_FAST)) {
    Serial.println("MAX30102 not found - check wiring");
    while (1);
  }
  Serial.print("Part ID 0x"); Serial.println(sensor.readPartID(), HEX);

  // LED 0x1F (6.2 mA), average 4, mode 2 = red + IR, 400 Hz, 411 us, 4096 nA
  // -> 100 samples per second in the FIFO
  sensor.setup(0x1F, 4, 2, 400, 411, 4096);
  resetWindow();
}

void loop() {
  sensor.check();                              // read new samples from the FIFO
  while (sensor.available()) {
    uint32_t red = sensor.getFIFORed();
    uint32_t ir  = sensor.getFIFOIR();
    sensor.nextSample();
    if (red == 0 && ir == 0) continue;         // the library's first buffered sample is empty

    if (checkForBeat(ir)) {
      long delta = millis() - lastBeat;
      lastBeat = millis();
      float bpm = 60000.0 / delta;
      if (bpm > 20 && bpm < 255) {
        rates[rateSpot++] = (byte)bpm;
        rateSpot %= RATE_SIZE;
        beatAvg = 0;
        for (byte i = 0; i < RATE_SIZE; i++) beatAvg += rates[i];
        beatAvg /= RATE_SIZE;
      }
    }

    redMin = min(redMin, red); redMax = max(redMax, red); redSum += red;
    irMin  = min(irMin, ir);   irMax  = max(irMax, ir);   irSum  += ir;
    if (++n >= WINDOW) {
      float irDc = irSum / n;
      Serial.print("IR=");    Serial.print((long)irDc);
      Serial.print(" RED=");  Serial.print((long)(redSum / n));
      if (irDc < 50000) {
        Serial.print("  no finger?");
      } else {
        float R = ((redMax - redMin) / (redSum / n)) / ((irMax - irMin) / irDc);
        float spo2 = -45.060 * R * R + 30.354 * R + 94.845;
        Serial.print("  BPM="); Serial.print(beatAvg);
        Serial.print("  R=");   Serial.print(R, 3);
        Serial.print("  SpO2="); Serial.print(spo2, 1);
      }
      Serial.print("  temp="); Serial.print(sensor.readTemperature(), 2);
      Serial.println(" C");
      resetWindow();
    }
  }
}
