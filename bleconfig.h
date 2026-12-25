#ifndef BLECONFIG_H
#define BLECONFIG_H

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <TFT_eSPI.h>
#include <PCF8574.h>
#include <nRF24L01.h>
#include <RF24.h>

#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEServer.h>
#include <BLEScan.h>
#include <BLEAdvertisedDevice.h>
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_wifi.h"

#include "Touchscreen.h"
#include "utils.h"
#include "subconfig.h"  // For cleanupSubGHz(), CC1101_*_PIN, and subghz_receive_active

// ==================== ESP32-DIV v2 (ESP32-S3) NRF24 & SD PINS ====================
// Shared Radio/SD SPI bus (FSPI) - change if your S3 board uses different pins
#define NRF24_SCK_PIN    12
#define NRF24_MISO_PIN   13
#define NRF24_MOSI_PIN   11

#define NRF24_1_CE_PIN   15
#define NRF24_1_CSN_PIN  4

#define NRF24_2_CE_PIN   47
#define NRF24_2_CSN_PIN  48

#define NRF24_3_CE_PIN   14
#define NRF24_3_CSN_PIN  21

#define SD_CS_PIN        10
// ================================================================================

// Release NRF24 radios and SPI bus before switching to SubGHz or SD card operations
void cleanupNRF24();

extern TFT_eSPI tft;
extern PCF8574 pcf;

namespace BleJammer {
  void blejamSetup();
  void blejamLoop();
}

namespace BleSpoofer {
  void spooferSetup();
  void spooferLoop();
}

namespace SourApple {
  void sourappleSetup();
  void sourappleLoop();
}

namespace BleScan {
  void bleScanSetup();
  void bleScanLoop();
}

namespace Scanner {
  void scannerSetup();
  void scannerLoop();
}

namespace Analyzer {
  void analyzerSetup();
  void analyzerLoop();
}

namespace WLANJammer {
  void wlanjammerSetup();
  void wlanjammerLoop();
}

namespace ProtoKill {
  void prokillSetup();
  void prokillLoop();
}

namespace BleSniffer {
  void blesnifferSetup();
  void blesnifferLoop();
  void blesnifferCleanup();
}

#endif // BLECONFIG_H