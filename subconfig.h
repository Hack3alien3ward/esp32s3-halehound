#ifndef SUBCONFIG_H
#define SUBCONFIG_H

#include "Touchscreen.h"
#include "utils.h"
#include "arduinoFFT.h"
#include <TFT_eSPI.h>
#include <PCF8574.h>
#include <ELECHOUSE_CC1101_SRC_DRV.h>

#include <RCSwitch.h>
#include <EEPROM.h>
#include <stdio.h>
#include <string>
#include <cstddef>
#include <Wire.h>

extern TFT_eSPI tft;
extern PCF8574 pcf;

// ==================== ESP32-DIV v2 (ESP32-S3) CC1101 PINS ====================
// Shared Radio/SD SPI bus (FSPI) - change if your S3 board uses different pins
#define CC1101_SCK_PIN   12
#define CC1101_MISO_PIN  13
#define CC1101_MOSI_PIN  11
#define CC1101_CS_PIN    5
#define CC1101_GDO0_PIN  6   // TX / RX data (replaces classic ESP32 pin 16, which is TFT_DC on S3)
#define CC1101_GDO2_PIN  3   // RX / interrupt (replaces classic ESP32 pin 26, which is SPI Flash on S3)
// ============================================================================

// Radio Switching Support
namespace replayat {
  extern RCSwitch mySwitch;           // RCSwitch instance for SubGHz receive
  extern bool subghz_receive_active;  // Flag: true when CC1101 has GDO interrupt attached
}

// Cleanup function - call BEFORE switching FROM SubGHz TO 2.4GHz modes
void cleanupSubGHz();

namespace replayat {
  void ReplayAttackSetup();
  void ReplayAttackLoop();
}

namespace SavedProfile {
  void saveSetup();
  void saveLoop();
}

namespace subjammer {
  void subjammerSetup();
  void subjammerLoop();
}

namespace subbrute {
  void subBruteSetup();
  void subBruteLoop();
}

#endif // SUBCONFIG_H