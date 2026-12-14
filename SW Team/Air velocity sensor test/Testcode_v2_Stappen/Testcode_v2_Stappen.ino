/*
 * PAV3015 (DFRobot SEN0639) - blaaskracht -> aantal stappen voor de hond
 * Board : Seeed XIAO ESP32-C6  (ESP32 core 3.x) | Library: DFRobot_PAV3000
 *
 * We tellen de luchtsnelheid op over de hele blaasbeurt (snelheid x tijd).
 * Lang + krachtig blazen = hogere score = verder lopen.
 */

#include <Wire.h>
#include "DFRobot_PAV3000.h"

DFRobot_PAV3000 fs;

// ---- Afstelbare parameters ----
const float START_MPS = 2.0;   // hierboven: blaasbeurt begint
const float STOP_MPS  = 1.0;   // hieronder: (bijna) geen lucht meer
const int   STOP_MS   = 300;   // zo lang onder STOP_MPS = beurt voorbij
const unsigned long SAMPLE_MS = 50;   // 20 metingen/seconde

// Omrekening score -> stappen (KALIBREER dit, zie onder)
const float STAPPEN_PER_SCORE = 0.5;
const int   MIN_STAPPEN = 1;
const int   MAX_STAPPEN = 10;  // plafond zodat één mega-blaas niet eindeloos loopt

// ---- Interne toestand ----
bool  blazen = false;
float score  = 0;
unsigned long laatsteSample = 0;
unsigned long onderDrempelSinds = 0;

void setup() {
  Serial.begin(115200);
  delay(300);
  Wire.begin();
  while (!fs.setRange(AIRFLOW_RANGE_15_MPS)) {
    Serial.println("Sensor init error - check bedrading/voeding (3V3)");
    delay(500);
  }
  Serial.println("PAV3015 init OK - blaas maar!");
}

void loop() {
  if (millis() - laatsteSample < SAMPLE_MS) return;
  float dt = (millis() - laatsteSample) / 1000.0;   // seconden sinds vorige meting
  laatsteSample = millis();

  float mps = fs.readMeterPerSec();

  if (!blazen) {
    if (mps > START_MPS) {                 // begin van een blaasbeurt
      blazen = true;
      score = 0;
      onderDrempelSinds = 0;
      Serial.println("-- blaasbeurt gestart --");
    }
  } else {
    if (mps > STOP_MPS) {                   // tijdens blazen: optellen
      score += mps * dt;
      onderDrempelSinds = 0;
    } else {                                // even geen lucht
      if (onderDrempelSinds == 0) onderDrempelSinds = millis();
      if (millis() - onderDrempelSinds > STOP_MS) {   // beurt afgelopen
        int stappen = (int)round(score * STAPPEN_PER_SCORE);
        if (stappen < MIN_STAPPEN) stappen = MIN_STAPPEN;
        if (stappen > MAX_STAPPEN) stappen = MAX_STAPPEN;

        Serial.print("score=");  Serial.print(score, 2);
        Serial.print("  -> stappen="); Serial.println(stappen);
        // >>> LATER: stuur 'stappen' via ESP-NOW naar de BiBoard <<<

        blazen = false;
      }
    }
  }
}