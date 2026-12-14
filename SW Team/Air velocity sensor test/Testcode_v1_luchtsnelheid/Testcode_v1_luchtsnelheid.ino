/*
 * PAV3015 (DFRobot SEN0639) luchtstroomsensor — testcode
 * Board : Seeed XIAO ESP32-C6  (ESP32 Arduino core 3.x)
 * Library: DFRobot_PAV3000  (Library Manager, of github.com/DFRobot/DFRobot_PAV3000)
 *
 * Bedrading (I2C) — voed de sensor op 3,3 V (XIAO = 3,3 V logica):
 *   Sensor VCC -> XIAO 3V3
 *   Sensor GND -> XIAO GND
 *   Sensor SDA -> XIAO D4 (SDA)
 *   Sensor SCL -> XIAO D5 (SCL)
 */

#include <Wire.h>
#include "DFRobot_PAV3000.h"

DFRobot_PAV3000 fs;

const float BLAAS_DREMPEL_MPS = 2.0;  // pas aan na het testen

void setup() {
  Serial.begin(115200);
  delay(300);
  Wire.begin();  // XIAO ESP32-C6: standaard SDA=D4, SCL=D5

  // Init op bereik 0-15 m/s; blijft proberen tot de sensor antwoordt.
  while (!fs.setRange(AIRFLOW_RANGE_15_MPS)) {
    Serial.println("Sensor init error - check bedrading en voeding (3V3)");
    delay(500);
  }
  Serial.println("PAV3015 init OK");
}

void loop() {
  int raw = fs.readRaw();
  float mps = fs.readMeterPerSec();

  Serial.print("raw=");
  Serial.print(raw);
  Serial.print("\tsnelheid=");
  Serial.print(mps, 2);
  Serial.print(" m/s");
  if (mps > BLAAS_DREMPEL_MPS) Serial.print("   -> BLAAS gedetecteerd!");
  Serial.println();

  delay(200);  // 5 metingen/seconde
}