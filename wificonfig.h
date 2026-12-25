#ifndef WIFICONFIG_H
#define WIFICONFIG_H

#include "Touchscreen.h"
#include "arduinoFFT.h"
#include "utils.h"

#include <WiFi.h>
#include <TFT_eSPI.h>
#include <PCF8574.h>

extern TFT_eSPI tft;
extern PCF8574 pcf;

// ==================== ESP32-DIV v2 (ESP32-S3) SD CARD PINS ====================
// Shared Radio/SD SPI bus (FSPI) - GPIO 5 is CC1101 CS on v2, NOT SD CS
#ifndef SD_SCK_PIN
  #define SD_SCK_PIN   12
#endif
#ifndef SD_MISO_PIN
  #define SD_MISO_PIN  13
#endif
#ifndef SD_MOSI_PIN
  #define SD_MOSI_PIN  11
#endif
#ifndef SD_CS_PIN
  #define SD_CS_PIN    10
#endif
// ==============================================================================

// Release SD card and SPI bus before switching to NRF24 / CC1101 operations
void cleanupSD();

#include <esp_wifi.h>
#include "esp_wifi_types.h"
#include "esp_system.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include <stdio.h>
#include <string>
#include <cstddef>
#include <Wire.h>
#include <Preferences.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <EEPROM.h>
#include <SD.h>
#include <Update.h>
#include <ESPmDNS.h>
using namespace std;

namespace PacketMonitor {
  void ptmSetup();
  void ptmLoop();
}

namespace BeaconSpammer {
  void beaconSpamSetup();
  void beaconSpamLoop();
}

namespace DeauthDetect {
  void deauthdetectSetup();
  void deauthdetectLoop();
}

namespace WifiScan {
  void wifiscanSetup();
  void wifiscanLoop();
}

namespace CaptivePortal {
  void cportalSetup();
  void cportalLoop();
}

namespace Deauther {
  void deautherSetup();
  void deautherLoop();
}

namespace FirmwareUpdate {
  void updateSetup();
  void updateLoop();
}

#endif // WIFICONFIG_H