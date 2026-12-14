/*
 * XIAO ESP32-C6 - luchtsnelheid live via Bluetooth (BLE)
 * C6 = enkel BLE (geen klassieke Bluetooth / geen COM-poort-pairing).
 * Library: DFRobot_PAV3000 + de BLE-lib die al in de ESP32-core zit (niets extra installeren).
 */
#include <Wire.h>
#include "DFRobot_PAV3000.h"
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>

// Nordic UART Service (NUS) - herkend door veel BLE-apps
#define SERVICE_UUID "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define TX_UUID      "6e400003-b5a3-f393-e0a9-e50e24dcca9e"  // device -> pc (notify)

DFRobot_PAV3000 fs;
BLECharacteristic *txChar;
bool verbonden = false;

class ServerCB : public BLEServerCallbacks {
  void onConnect(BLEServer* s) override    { verbonden = true;  Serial.println("PC verbonden"); }
  void onDisconnect(BLEServer* s) override { verbonden = false; s->getAdvertising()->start(); }
};

void setup() {
  Serial.begin(115200);
  delay(300);
  Wire.begin();
  while (!fs.setRange(AIRFLOW_RANGE_15_MPS)) { Serial.println("sensor init error"); delay(500); }

  BLEDevice::init("Bittle-Adem");                 // deze naam zie je in de app
  BLEServer *server = BLEDevice::createServer();
  server->setCallbacks(new ServerCB());
  BLEService *svc = server->createService(SERVICE_UUID);
  txChar = svc->createCharacteristic(TX_UUID,
             BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  txChar->addDescriptor(new BLE2902());           // zie noot als dit niet compileert
  svc->start();
  BLEAdvertising *adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(SERVICE_UUID);
  adv->start();
  Serial.println("BLE aan: zoek naar 'Bittle-Adem'");
}

void loop() {
  float mps = fs.readMeterPerSec();
  char buf[16];
  dtostrf(mps, 0, 2, buf);                         // bv. "3.14"
  txChar->setValue((uint8_t*)buf, strlen(buf));
  if (verbonden) txChar->notify();
  Serial.println(buf);
  delay(200);
}