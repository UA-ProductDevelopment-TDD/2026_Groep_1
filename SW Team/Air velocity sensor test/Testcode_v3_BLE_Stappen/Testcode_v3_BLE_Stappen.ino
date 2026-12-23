/*
 * PAV3015 (DFRobot SEN0639) - blaaskracht -> aantal stappen, LIVE via Bluetooth (BLE)
 * Board : Seeed XIAO ESP32-C6  (ESP32 core 3.x) | Library: DFRobot_PAV3000
 *
 * Dit is v2 (stappen-berekening) + de BLE-verzending uit Bluetooth_test_v1, samengevoegd.
 * De blazer rekent dus zelf het aantal stappen uit en stuurt alles naar de APP.
 *
 * De app verbindt met deze XIAO (naam "Bittle-Adem") en krijgt TWEE soorten berichtjes:
 *   "M<getal>"  = live luchtsnelheid in m/s   (bv. "M3.14")  -> voor de animatie/feedback
 *   "S<getal>"  = eindresultaat, aantal stappen 1-10 (bv. "S5") -> app stuurt dit als "v5" naar de hond
 *
 * De app filtert op NAAM "Bittle-Adem" (niet enkel op de service-UUID),
 * want de hond gebruikt dezelfde Nordic-UART-service.
 */

#include <Wire.h>
#include "DFRobot_PAV3000.h"
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// ---- BLE: Nordic UART Service (NUS) ----
#define SERVICE_UUID "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define TX_UUID      "6e400003-b5a3-f393-e0a9-e50e24dcca9e"  // device -> app (notify)

// ---- Afstelbare parameters (zelfde als v2) ----
const float START_MPS = 2.0;   // hierboven: blaasbeurt begint
const float STOP_MPS  = 1.0;   // hieronder: (bijna) geen lucht meer
const int   STOP_MS   = 300;   // zo lang onder STOP_MPS = beurt voorbij
const unsigned long SAMPLE_MS   = 50;   // 20 metingen/seconde (voor de berekening)
const unsigned long BLE_SEND_MS = 100;  // live m/s hoogstens 10x/sec versturen (BLE niet overladen)

// Omrekening score -> stappen (KALIBREER dit)
const float STAPPEN_PER_SCORE = 0.5;
const int   MIN_STAPPEN = 1;
const int   MAX_STAPPEN = 10;  // plafond zodat één mega-blaas niet eindeloos loopt

// ---- Objecten / toestand ----
DFRobot_PAV3000 fs;
BLECharacteristic *txChar;
bool verbonden = false;

bool  blazen = false;
float score  = 0;
unsigned long laatsteSample = 0;
unsigned long laatsteBleSend = 0;
unsigned long onderDrempelSinds = 0;

// Stuur een tekstje via BLE (en ook naar de Serial Monitor om te debuggen)
void stuur(const char *msg) {
  if (verbonden && txChar) {
    txChar->setValue((uint8_t*)msg, strlen(msg));
    txChar->notify();
  }
  Serial.println(msg);
}

class ServerCB : public BLEServerCallbacks {
  void onConnect(BLEServer* s) override    { verbonden = true;  Serial.println("App verbonden"); }
  void onDisconnect(BLEServer* s) override { verbonden = false; s->getAdvertising()->start(); }
};

void setup() {
  Serial.begin(115200);
  delay(300);

  // Sensor
  Wire.begin();
  while (!fs.setRange(AIRFLOW_RANGE_15_MPS)) {
    Serial.println("Sensor init error - check bedrading/voeding (3V3)");
    delay(500);
  }

  // BLE
  BLEDevice::init("Bittle-Adem");                 // deze naam zie je in de app
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCB());
  BLEService *svc = server->createService(SERVICE_UUID);
  txChar = svc->createCharacteristic(TX_UUID,
             BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  txChar->addDescriptor(new BLE2902());
  svc->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->start();

  Serial.println("Klaar - BLE aan (zoek 'Bittle-Adem'), blaas maar!");
}

void loop() {
  if (millis() - laatsteSample < SAMPLE_MS) return;
  float dt = (millis() - laatsteSample) / 1000.0;   // seconden sinds vorige meting
  laatsteSample = millis();

  float mps = fs.readMeterPerSec();

  // --- live m/s doorsturen (throttled) zodat de app de animatie kan tonen ---
  if (millis() - laatsteBleSend >= BLE_SEND_MS) {
    laatsteBleSend = millis();
    char buf[16];
    buf[0] = 'M';
    dtostrf(mps, 0, 2, buf + 1);                     // bv. "M3.14"
    stuur(buf);
  }

  // --- blaasbeurt detecteren + score opbouwen ---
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

        // eindresultaat naar de app: "S5" -> app stuurt "v5" naar de hond
        char buf[8];
        snprintf(buf, sizeof(buf), "S%d", stappen);
        Serial.print("score="); Serial.print(score, 2); Serial.print("  -> ");
        stuur(buf);

        blazen = false;
      }
    }
  }
}
