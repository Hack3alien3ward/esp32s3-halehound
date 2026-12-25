#include <Arduino.h>
#include <TFT_eSPI.h>
#include <Wire.h>
#include <PCF8574.h>

#include "Touchscreen.h"
#include "wificonfig.h"
#include "bleconfig.h"
#include "subconfig.h"
#include "utils.h"
#include "shared.h"
#include "icon.h"
#include "skull_bg.h"

// ==================== ESP32-S3 PIN CONFIGURATION ====================
// Update these pins to match your specific ESP32-S3 board schematic.
// IMPORTANT FOR ESP32-S3:
//   - GPIO 25 does NOT exist on ESP32-S3.
//   - GPIOs 26-32 are wired internally to SPI Flash (using them crashes the board).
//   - GPIOs 33-37 are also reserved on Octal PSRAM/Flash (e.g. N16R8) modules.

#define I2C_SDA_PIN         8     // ESP32-S3 default SDA (change if your board uses another pin)
#define I2C_SCL_PIN         9     // ESP32-S3 default SCL (change if your board uses another pin)
#define PCF_ADDR            0x20  // PCF8574 I2C address (0x20-0x27, or 0x38-0x3F for PCF8574A)

#define BACKLIGHT_PIN       4     // TFT backlight pin (-1 if wired to 3.3V or handled by TFT_eSPI)

// SubGHz CC1101 GDO pins (original classic-ESP32 sketch hardcoded GPIO 26 & 16;
// GPIO 26 crashes ESP32-S3). Set to your S3 GDO pins, or -1 to let subconfig.h handle them.
#define SUBGHZ_GDO0_PIN     -1
#define SUBGHZ_GDO2_PIN     -1

// Set to 0 temporarily if readBatteryVoltage() in utils.cpp still reads
// classic-ESP32 GPIO 36 and causes crashes or bad readings on your S3.
#define ENABLE_BATTERY_ADC  1
// ====================================================================

// PCF8574 expander pin indices (P0-P7 on the PCF8574 chip, not ESP32 GPIOs)
#define BTN_UP      7
#define BTN_DOWN    5
#define BTN_LEFT    3
#define BTN_RIGHT   4
#define BTN_SELECT  6

TFT_eSPI tft = TFT_eSPI();
PCF8574 pcf(PCF_ADDR, (uint8_t)I2C_SDA_PIN, (uint8_t)I2C_SCL_PIN);

bool pcf_available = false;
bool feature_exit_requested = false;

const int NUM_MENU_ITEMS = 8;
const char *menu_items[NUM_MENU_ITEMS] = {
  "WiFi",
  "Bluetooth",
  "2.4GHz",
  "SubGHz",
  "IR Remote",
  "Tools",
  "Setting",
  "About"
};

const unsigned char *bitmap_icons[NUM_MENU_ITEMS] = {
  bitmap_icon_skull_wifi,
  bitmap_icon_skull_bluetooth,
  bitmap_icon_skull_jammer,
  bitmap_icon_skull_subghz,
  bitmap_icon_skull_ir,
  bitmap_icon_skull_tools,
  bitmap_icon_skull_setting,
  bitmap_icon_skull_about
};

int current_menu_index = 0;
bool is_main_menu = false;

const int NUM_SUBMENU_ITEMS = 7;
const char *submenu_items[NUM_SUBMENU_ITEMS] = {
  "Packet Monitor",
  "Beacon Spammer",
  "WiFi Deauther",
  "Deauth Detector",
  "WiFi Scanner",
  "Captive Portal",
  "Back to Main Menu"
};

const int bluetooth_NUM_SUBMENU_ITEMS = 6;
const char *bluetooth_submenu_items[bluetooth_NUM_SUBMENU_ITEMS] = {
  "BLE Jammer",
  "BLE Spoofer",
  "Sour Apple",
  "Sniffer",
  "BLE Scanner",
  "Back to Main Menu"
};

const int nrf_NUM_SUBMENU_ITEMS = 5;
const char *nrf_submenu_items[nrf_NUM_SUBMENU_ITEMS] = {
  "Scanner",
  "Spectrum Analyzer",
  "WLAN Jammer",
  "Proto Kill",
  "Back to Main Menu"
};

const int subghz_NUM_SUBMENU_ITEMS = 5;
const char *subghz_submenu_items[subghz_NUM_SUBMENU_ITEMS] = {
  "Replay Attack",
  "Brute Force",
  "SubGHz Jammer",
  "Saved Profile",
  "Back to Main Menu"
};

const int tools_NUM_SUBMENU_ITEMS = 3;
const char *tools_submenu_items[tools_NUM_SUBMENU_ITEMS] = {
  "Serial Monitor",
  "Update Firmware",
  "Back to Main Menu"
};

const int settings_NUM_SUBMENU_ITEMS = 4;
const char *settings_submenu_items[settings_NUM_SUBMENU_ITEMS] = {
  "Brightness",
  "Screen Timeout",
  "Device Info",
  "Back to Main Menu"
};

const int ir_NUM_SUBMENU_ITEMS = 3;
const char *ir_submenu_items[ir_NUM_SUBMENU_ITEMS] = {
  "Record [Coming soon]",
  "Saved Profile [Coming soon]",
  "Back to Main Menu"
};

const int about_NUM_SUBMENU_ITEMS = 1;
const char *about_submenu_items[about_NUM_SUBMENU_ITEMS] = {
  "Back to Main Menu"
};

int current_submenu_index = 0;
bool in_sub_menu = false;

const char **active_submenu_items = nullptr;
int active_submenu_size = 0;
const unsigned char **active_submenu_icons = nullptr;

const unsigned char *wifi_submenu_icons[NUM_SUBMENU_ITEMS] = {
  bitmap_icon_wifi,         // Packet Monitor
  bitmap_icon_antenna,      // Beacon Spammer
  bitmap_icon_wifi_jammer,  // WiFi Deauther
  bitmap_icon_eye2,         // Deauth Detector
  bitmap_icon_jammer,       // WiFi Scanner
  bitmap_icon_bash,         // Captive Portal
  bitmap_icon_go_back
};

const unsigned char *bluetooth_submenu_icons[bluetooth_NUM_SUBMENU_ITEMS] = {
  bitmap_icon_ble_jammer,   // BLE Jammer
  bitmap_icon_spoofer,      // BLE Spoofer
  bitmap_icon_apple,        // Sour Apple
  bitmap_icon_analyzer,     // Sniffer
  bitmap_icon_graph,        // BLE Scanner
  bitmap_icon_go_back
};

const unsigned char *nrf_submenu_icons[nrf_NUM_SUBMENU_ITEMS] = {
  bitmap_icon_scanner,      // Scanner
  bitmap_icon_analyzer,     // Spectrum Analyzer
  bitmap_icon_wifi_jammer,  // WLAN Jammer
  bitmap_icon_kill,         // Proto Kill
  bitmap_icon_go_back
};

const unsigned char *subghz_submenu_icons[subghz_NUM_SUBMENU_ITEMS] = {
  bitmap_icon_antenna,      // Replay Attack
  bitmap_icon_skull,        // Brute Force
  bitmap_icon_no_signal,    // SubGHz Jammer
  bitmap_icon_list,         // Saved Profile
  bitmap_icon_go_back
};

const unsigned char *tools_submenu_icons[tools_NUM_SUBMENU_ITEMS] = {
  bitmap_icon_bash,         // Serial Monitor
  bitmap_icon_follow,       // Update Firmware
  bitmap_icon_go_back
};

const unsigned char *settings_submenu_icons[settings_NUM_SUBMENU_ITEMS] = {
  bitmap_icon_led,          // Brightness
  bitmap_icon_eye2,         // Screen Timeout
  bitmap_icon_stat,         // Device Info
  bitmap_icon_go_back
};

const unsigned char *ir_submenu_icons[ir_NUM_SUBMENU_ITEMS] = {
  bitmap_icon_question,
  bitmap_icon_question,
  bitmap_icon_go_back
};

const unsigned char *about_submenu_icons[about_NUM_SUBMENU_ITEMS] = {
  bitmap_icon_go_back
};

float currentBatteryVoltage = 0.0;
unsigned long last_interaction_time = 0;

int brightness_level = 255;       // Default full brightness
int screen_timeout_seconds = 60;  // Default 60 seconds (0 = OFF)
bool backlight_asleep = false;

int last_submenu_index = -1;
bool submenu_initialized = false;
int last_menu_index = -1;
bool menu_initialized = false;
bool about_drawn = false;

// Forward declarations
void displayMenu();
void displaySubmenu();
void handleButtons();

// ==================== HARDWARE HELPERS ====================

float safeReadBatteryVoltage() {
#if ENABLE_BATTERY_ADC
  return readBatteryVoltage();
#else
  return 4.20f;
#endif
}

void setBacklight(int level) {
#if BACKLIGHT_PIN >= 0
  analogWrite(BACKLIGHT_PIN, constrain(level, 0, 255));
#else
  (void)level;
#endif
}

void wakeBacklight() {
  last_interaction_time = millis();
  if (backlight_asleep) {
    backlight_asleep = false;
    setBacklight(brightness_level);
  }
}

void manageBacklight() {
#if BACKLIGHT_PIN >= 0
  if (screen_timeout_seconds <= 0 || feature_active) {
    if (backlight_asleep) {
      backlight_asleep = false;
      setBacklight(brightness_level);
    }
    return;
  }

  unsigned long timeout_ms = (unsigned long)screen_timeout_seconds * 1000UL;
  if (!backlight_asleep && (millis() - last_interaction_time > timeout_ms)) {
    backlight_asleep = true;
    setBacklight(0);
  }
#endif
}

bool isButtonPressed(int buttonPin) {
  // Guard against stuck-pressed state if PCF8574 is disconnected or on wrong I2C pins
  if (!pcf_available) return false;
  return !pcf.digitalRead(buttonPin);
}

void waitButtonRelease(int buttonPin) {
  while (isButtonPressed(buttonPin)) {
    delay(10);
    yield();
  }
}

void prepareSubGHzPins() {
#if SUBGHZ_GDO2_PIN >= 0
  pinMode(SUBGHZ_GDO2_PIN, INPUT);
#endif
#if SUBGHZ_GDO0_PIN >= 0
  pinMode(SUBGHZ_GDO0_PIN, INPUT);
#endif
}

void scanI2CBus() {
  Serial.printf("[I2C] Scanning bus on SDA=%d, SCL=%d...\n", I2C_SDA_PIN, I2C_SCL_PIN);
  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf("[I2C] Found device at 0x%02X\n", addr);
      found++;
    }
  }
  if (found == 0) {
    Serial.println("[I2C] No I2C devices found! Check I2C_SDA_PIN / I2C_SCL_PIN wiring.");
  }
}

// ==================== MENU HELPERS ====================

void updateActiveSubmenu() {
  switch (current_menu_index) {
    case 0:  // WiFi
      active_submenu_items = submenu_items;
      active_submenu_size = NUM_SUBMENU_ITEMS;
      active_submenu_icons = wifi_submenu_icons;
      break;
    case 1:  // Bluetooth
      active_submenu_items = bluetooth_submenu_items;
      active_submenu_size = bluetooth_NUM_SUBMENU_ITEMS;
      active_submenu_icons = bluetooth_submenu_icons;
      break;
    case 2:  // 2.4GHz (NRF)
      active_submenu_items = nrf_submenu_items;
      active_submenu_size = nrf_NUM_SUBMENU_ITEMS;
      active_submenu_icons = nrf_submenu_icons;
      break;
    case 3:  // SubGHz
      active_submenu_items = subghz_submenu_items;
      active_submenu_size = subghz_NUM_SUBMENU_ITEMS;
      active_submenu_icons = subghz_submenu_icons;
      break;
    case 4:  // IR
      active_submenu_items = ir_submenu_items;
      active_submenu_size = ir_NUM_SUBMENU_ITEMS;
      active_submenu_icons = ir_submenu_icons;
      break;
    case 5:  // Tools
      active_submenu_items = tools_submenu_items;
      active_submenu_size = tools_NUM_SUBMENU_ITEMS;
      active_submenu_icons = tools_submenu_icons;
      break;
    case 6:  // Settings
      active_submenu_items = settings_submenu_items;
      active_submenu_size = settings_NUM_SUBMENU_ITEMS;
      active_submenu_icons = settings_submenu_icons;
      break;
    case 7:  // About
      active_submenu_items = about_submenu_items;
      active_submenu_size = about_NUM_SUBMENU_ITEMS;
      active_submenu_icons = about_submenu_icons;
      break;
    default:
      active_submenu_items = nullptr;
      active_submenu_size = 0;
      active_submenu_icons = nullptr;
      break;
  }
}

void returnToMainMenu() {
  in_sub_menu = false;
  is_main_menu = false;
  feature_active = false;
  feature_exit_requested = false;
  about_drawn = false;
  menu_initialized = false;
  displayMenu();
  waitButtonRelease(BTN_SELECT);
  delay(150);
}

void runFeatureWithCleanup(void (*setupFn)(), void (*loopFn)(), void (*cleanupFn)()) {
  in_sub_menu = true;
  feature_active = true;
  feature_exit_requested = false;

  if (setupFn) setupFn();

  while (!feature_exit_requested) {
    if (loopFn) loopFn();

    if (isButtonPressed(BTN_SELECT)) {
      feature_exit_requested = true;
      waitButtonRelease(BTN_SELECT);
      break;
    }
    yield();
  }

  if (cleanupFn) cleanupFn();

  in_sub_menu = true;
  is_main_menu = false;
  submenu_initialized = false;
  feature_active = false;
  feature_exit_requested = false;
  wakeBacklight();
  displaySubmenu();
  delay(200);
}

void runFeature(void (*setupFn)(), void (*loopFn)()) {
  runFeatureWithCleanup(setupFn, loopFn, nullptr);
}

// Returns touched submenu item index, or -1 if no submenu item was touched
int checkSubmenuTouch() {
  if (!ts.touched() || feature_active) return -1;

  TS_Point p = ts.getPoint();
  delay(10);

  int x = ::map(p.x, TS_MINX, TS_MAXX, 0, 239);
  int y = ::map(p.y, TS_MAXY, TS_MINY, 0, 319);

  for (int i = 0; i < active_submenu_size; i++) {
    int yPos = 30 + i * 30;
    if (i == active_submenu_size - 1) yPos += 10;

    int button_x1 = 10;
    int button_y1 = yPos;
    int button_x2 = 220;
    int button_y2 = yPos + (i == active_submenu_size - 1 ? 40 : 30);

    if (x >= button_x1 && x <= button_x2 && y >= button_y1 && y <= button_y2) {
      current_submenu_index = i;
      wakeBacklight();
      displaySubmenu();
      delay(200);
      return i;
    }
  }
  return -1;
}

// Handles UP/DOWN navigation inside any submenu
void handleSubmenuUpDown() {
  if (active_submenu_size <= 0) return;

  if (isButtonPressed(BTN_UP)) {
    current_submenu_index = (current_submenu_index - 1 + active_submenu_size) % active_submenu_size;
    wakeBacklight();
    displaySubmenu();
    delay(200);
  }

  if (isButtonPressed(BTN_DOWN)) {
    current_submenu_index = (current_submenu_index + 1) % active_submenu_size;
    wakeBacklight();
    displaySubmenu();
    delay(200);
  }
}

// ==================== DISPLAY ROUTINES ====================

void displaySubmenu() {
  menu_initialized = false;
  last_menu_index = -1;

  tft.setTextFont(2);
  tft.setTextSize(1);

  if (!submenu_initialized) {
    tft.fillScreen(TFT_BLACK);
    about_drawn = false;

    for (int i = 0; i < active_submenu_size; i++) {
      int yPos = 30 + i * 30;
      if (i == active_submenu_size - 1) yPos += 10;

      tft.setTextColor(SHREDDY_TEAL, TFT_BLACK);
      tft.drawBitmap(10, yPos, active_submenu_icons[i], 16, 16, SHREDDY_TEAL);
      tft.setCursor(30, yPos);
      if (i < active_submenu_size - 1) {
        tft.print("| ");
      }
      tft.print(active_submenu_items[i]);
    }

    submenu_initialized = true;
    last_submenu_index = -1;
  }

  if (last_submenu_index != current_submenu_index) {
    if (last_submenu_index >= 0 && last_submenu_index < active_submenu_size) {
      int prev_yPos = 30 + last_submenu_index * 30;
      if (last_submenu_index == active_submenu_size - 1) prev_yPos += 10;

      tft.setTextColor(SHREDDY_TEAL, TFT_BLACK);
      tft.drawBitmap(10, prev_yPos, active_submenu_icons[last_submenu_index], 16, 16, SHREDDY_TEAL);
      tft.setCursor(30, prev_yPos);
      if (last_submenu_index < active_submenu_size - 1) {
        tft.print("| ");
      }
      tft.print(active_submenu_items[last_submenu_index]);
    }

    if (current_submenu_index >= 0 && current_submenu_index < active_submenu_size) {
      int new_yPos = 30 + current_submenu_index * 30;
      if (current_submenu_index == active_submenu_size - 1) new_yPos += 10;

      tft.setTextColor(ORANGE, TFT_BLACK);
      tft.drawBitmap(10, new_yPos, active_submenu_icons[current_submenu_index], 16, 16, ORANGE);
      tft.setCursor(30, new_yPos);
      if (current_submenu_index < active_submenu_size - 1) {
        tft.print("| ");
      }
      tft.print(active_submenu_items[current_submenu_index]);
    }

    last_submenu_index = current_submenu_index;
  }

  drawStatusBar(currentBatteryVoltage, true);
}

const int COLUMN_WIDTH = 120;
const int X_OFFSET_LEFT = 10;
const int X_OFFSET_RIGHT = X_OFFSET_LEFT + COLUMN_WIDTH;
const int Y_START = 30;
const int Y_SPACING = 75;

void displayMenu() {
  submenu_initialized = false;
  last_submenu_index = -1;
  about_drawn = false;
  tft.setTextFont(2);

  if (!menu_initialized) {
    tft.fillScreen(TFT_BLACK);

    int skullX = (240 - SKULL_BG_WIDTH) / 2;
    int skullY = (320 - SKULL_BG_HEIGHT) / 2;
    tft.drawBitmap(skullX, skullY, skull_bg_bitmap, SKULL_BG_WIDTH, SKULL_BG_HEIGHT, 0x4808);

    for (int i = 0; i < NUM_MENU_ITEMS; i++) {
      int column = i / 4;
      int row = i % 4;
      int x_position = (column == 0) ? X_OFFSET_LEFT : X_OFFSET_RIGHT;
      int y_position = Y_START + row * Y_SPACING;

      tft.drawRoundRect(x_position, y_position, 100, 60, 5, HALEHOUND_CYAN);
      tft.drawBitmap(x_position + 42, y_position + 10, bitmap_icons[i], 16, 16, HALEHOUND_CYAN);

      tft.setTextColor(HALEHOUND_CYAN);
      int textWidth = 6 * strlen(menu_items[i]);
      int textX = x_position + (100 - textWidth) / 2;
      int textY = y_position + 30;
      tft.setCursor(textX, textY);
      tft.print(menu_items[i]);
    }
    menu_initialized = true;
    last_menu_index = -1;
  }

  if (last_menu_index != current_menu_index) {
    if (last_menu_index >= 0 && last_menu_index < NUM_MENU_ITEMS) {
      int column = last_menu_index / 4;
      int row = last_menu_index % 4;
      int x_position = (column == 0) ? X_OFFSET_LEFT : X_OFFSET_RIGHT;
      int y_position = Y_START + row * Y_SPACING;

      tft.drawRoundRect(x_position, y_position, 100, 60, 5, HALEHOUND_CYAN);
      tft.drawBitmap(x_position + 42, y_position + 10, bitmap_icons[last_menu_index], 16, 16, HALEHOUND_CYAN);
      tft.setTextColor(HALEHOUND_CYAN);
      int textWidth = 6 * strlen(menu_items[last_menu_index]);
      int textX = x_position + (100 - textWidth) / 2;
      int textY = y_position + 30;
      tft.setCursor(textX, textY);
      tft.print(menu_items[last_menu_index]);
    }

    int column = current_menu_index / 4;
    int row = current_menu_index % 4;
    int x_position = (column == 0) ? X_OFFSET_LEFT : X_OFFSET_RIGHT;
    int y_position = Y_START + row * Y_SPACING;

    tft.drawRoundRect(x_position, y_position, 100, 60, 5, HALEHOUND_MAGENTA);
    tft.drawBitmap(x_position + 42, y_position + 10, bitmap_icons[current_menu_index], 16, 16, HALEHOUND_MAGENTA);
    tft.setTextColor(HALEHOUND_MAGENTA);
    int textWidth = 6 * strlen(menu_items[current_menu_index]);
    int textX = x_position + (100 - textWidth) / 2;
    int textY = y_position + 30;
    tft.setCursor(textX, textY);
    tft.print(menu_items[current_menu_index]);

    last_menu_index = current_menu_index;
  }

  drawStatusBar(currentBatteryVoltage, true);
}

// ==================== SUBMENU HANDLERS ====================

void launchWiFiItem(int index) {
  switch (index) {
    case 0: runFeature(PacketMonitor::ptmSetup, PacketMonitor::ptmLoop); break;
    case 1: runFeature(BeaconSpammer::beaconSpamSetup, BeaconSpammer::beaconSpamLoop); break;
    case 2: runFeature(Deauther::deautherSetup, Deauther::deautherLoop); break;
    case 3: runFeature(DeauthDetect::deauthdetectSetup, DeauthDetect::deauthdetectLoop); break;
    case 4: runFeature(WifiScan::wifiscanSetup, WifiScan::wifiscanLoop); break;
    case 5: runFeature(CaptivePortal::cportalSetup, CaptivePortal::cportalLoop); break;
    case 6: returnToMainMenu(); break;
    default: break;
  }
}

void handleWiFiSubmenuButtons() {
  handleSubmenuUpDown();

  if (isButtonPressed(BTN_SELECT)) {
    wakeBacklight();
    delay(200);
    launchWiFiItem(current_submenu_index);
    return;
  }

  int touched = checkSubmenuTouch();
  if (touched >= 0) {
    launchWiFiItem(touched);
  }
}

void launchBluetoothItem(int index) {
  switch (index) {
    case 0: runFeature(BleJammer::blejamSetup, BleJammer::blejamLoop); break;
    case 1: runFeature(BleSpoofer::spooferSetup, BleSpoofer::spooferLoop); break;
    case 2: runFeature(SourApple::sourappleSetup, SourApple::sourappleLoop); break;
    case 3: runFeatureWithCleanup(BleSniffer::blesnifferSetup, BleSniffer::blesnifferLoop, BleSniffer::blesnifferCleanup); break;
    case 4: runFeature(BleScan::bleScanSetup, BleScan::bleScanLoop); break;
    case 5: returnToMainMenu(); break;
    default: break;
  }
}

void handleBluetoothSubmenuButtons() {
  handleSubmenuUpDown();

  if (isButtonPressed(BTN_SELECT)) {
    wakeBacklight();
    delay(200);
    launchBluetoothItem(current_submenu_index);
    return;
  }

  int touched = checkSubmenuTouch();
  if (touched >= 0) {
    launchBluetoothItem(touched);
  }
}

void launchNRFItem(int index) {
  switch (index) {
    case 0: runFeature(Scanner::scannerSetup, Scanner::scannerLoop); break;
    case 1: runFeature(Analyzer::analyzerSetup, Analyzer::analyzerLoop); break;
    case 2: runFeature(WLANJammer::wlanjammerSetup, WLANJammer::wlanjammerLoop); break;
    case 3: runFeature(ProtoKill::prokillSetup, ProtoKill::prokillLoop); break;
    case 4: returnToMainMenu(); break;
    default: break;
  }
}

void handleNRFSubmenuButtons() {
  handleSubmenuUpDown();

  if (isButtonPressed(BTN_SELECT)) {
    wakeBacklight();
    delay(200);
    launchNRFItem(current_submenu_index);
    return;
  }

  int touched = checkSubmenuTouch();
  if (touched >= 0) {
    launchNRFItem(touched);
  }
}

void launchSubGHzItem(int index) {
  switch (index) {
    case 0:
      prepareSubGHzPins();
      runFeature(replayat::ReplayAttackSetup, replayat::ReplayAttackLoop);
      break;
    case 1:
      prepareSubGHzPins();
      runFeature(subbrute::subBruteSetup, subbrute::subBruteLoop);
      break;
    case 2:
      prepareSubGHzPins();
      runFeature(subjammer::subjammerSetup, subjammer::subjammerLoop);
      break;
    case 3:
      prepareSubGHzPins();
      runFeature(SavedProfile::saveSetup, SavedProfile::saveLoop);
      break;
    case 4:
      returnToMainMenu();
      break;
    default:
      break;
  }
}

void handleSubGHzSubmenuButtons() {
  handleSubmenuUpDown();

  if (isButtonPressed(BTN_SELECT)) {
    wakeBacklight();
    delay(200);
    launchSubGHzItem(current_submenu_index);
    return;
  }

  int touched = checkSubmenuTouch();
  if (touched >= 0) {
    launchSubGHzItem(touched);
  }
}

// ==================== SETTINGS MENU ====================

void displayBrightnessControl() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(ORANGE, TFT_BLACK);
  tft.setTextFont(2);
  tft.setTextSize(1);
  tft.setCursor(60, 20);
  tft.print("BRIGHTNESS");

  tft.drawRect(30, 80, 180, 30, SHREDDY_TEAL);
  int bar_width = ::map(brightness_level, 0, 255, 0, 176);
  tft.fillRect(32, 82, bar_width, 26, ORANGE);

  tft.setCursor(90, 130);
  tft.setTextColor(SHREDDY_TEAL, TFT_BLACK);
  int percent = ::map(brightness_level, 0, 255, 0, 100);
  tft.printf("%d%%", percent);

  tft.setCursor(30, 200);
  tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
  tft.print("LEFT/RIGHT: Adjust");
  tft.setCursor(30, 220);
  tft.print("SELECT: Save & Exit");

  drawStatusBar(currentBatteryVoltage, true);
}

void brightnessControlLoop() {
  displayBrightnessControl();

  while (!feature_exit_requested) {
    if (isButtonPressed(BTN_LEFT)) {
      brightness_level = max(10, brightness_level - 25);
      setBacklight(brightness_level);
      displayBrightnessControl();
      delay(150);
    }
    if (isButtonPressed(BTN_RIGHT)) {
      brightness_level = min(255, brightness_level + 25);
      setBacklight(brightness_level);
      displayBrightnessControl();
      delay(150);
    }
    if (isButtonPressed(BTN_SELECT)) {
      feature_exit_requested = true;
      waitButtonRelease(BTN_SELECT);
      delay(150);
      break;
    }
    delay(50);
    yield();
  }
}

void displayScreenTimeout() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(ORANGE, TFT_BLACK);
  tft.setTextFont(2);
  tft.setTextSize(1);
  tft.setCursor(40, 20);
  tft.print("SCREEN TIMEOUT");

  tft.setCursor(80, 100);
  tft.setTextColor(SHREDDY_TEAL, TFT_BLACK);
  tft.setTextSize(2);
  if (screen_timeout_seconds == 0) {
    tft.print("OFF");
  } else {
    tft.printf("%ds", screen_timeout_seconds);
  }
  tft.setTextSize(1);

  tft.setCursor(30, 200);
  tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
  tft.print("LEFT/RIGHT: Adjust");
  tft.setCursor(30, 220);
  tft.print("SELECT: Save & Exit");

  drawStatusBar(currentBatteryVoltage, true);
}

void screenTimeoutLoop() {
  displayScreenTimeout();
  const int timeout_options[] = { 0, 15, 30, 60, 120, 300 };
  const int num_options = 6;
  int current_option = 3;  // Default to 60s

  for (int i = 0; i < num_options; i++) {
    if (timeout_options[i] == screen_timeout_seconds) {
      current_option = i;
      break;
    }
  }

  while (!feature_exit_requested) {
    if (isButtonPressed(BTN_LEFT)) {
      current_option = max(0, current_option - 1);
      screen_timeout_seconds = timeout_options[current_option];
      displayScreenTimeout();
      delay(200);
    }
    if (isButtonPressed(BTN_RIGHT)) {
      current_option = min(num_options - 1, current_option + 1);
      screen_timeout_seconds = timeout_options[current_option];
      displayScreenTimeout();
      delay(200);
    }
    if (isButtonPressed(BTN_SELECT)) {
      feature_exit_requested = true;
      waitButtonRelease(BTN_SELECT);
      delay(150);
      break;
    }
    delay(50);
    yield();
  }
}

void displayDeviceInfo() {
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(ORANGE, TFT_BLACK);
  tft.setTextFont(2);
  tft.setTextSize(1);
  tft.setCursor(60, 10);
  tft.print("DEVICE INFO");

  tft.setTextColor(SHREDDY_TEAL, TFT_BLACK);
  int y = 50;

  tft.setCursor(10, y);
  tft.print("Device: ESP32-DIV (S3)");
  y += 25;
  tft.setCursor(10, y);
  tft.print("Version: v2.5.0 - HaleHound");
  y += 25;
  tft.setCursor(10, y);
  tft.print("By: HaleHound (JMFH)");
  y += 25;
  tft.setCursor(10, y);
  tft.print("Original: CiferTech");
  y += 25;
  tft.setCursor(10, y);
  tft.printf("Free Heap: %u", (unsigned int)ESP.getFreeHeap());
  y += 25;
  tft.setCursor(10, y);
  tft.printf("CPU Freq: %uMHz", (unsigned int)ESP.getCpuFreqMHz());
  y += 25;
  tft.setCursor(10, y);
  tft.printf("Flash: %uMB", (unsigned int)(ESP.getFlashChipSize() / 1024 / 1024));
  y += 25;

  float voltage = safeReadBatteryVoltage();
  tft.setCursor(10, y);
  tft.printf("Battery: %.2fV", voltage);

  tft.setCursor(50, 280);
  tft.setTextColor(TFT_DARKGREY, TFT_BLACK);
  tft.print("SELECT: Back");

  drawStatusBar(currentBatteryVoltage, true);

  while (!feature_exit_requested) {
    if (isButtonPressed(BTN_SELECT)) {
      feature_exit_requested = true;
      waitButtonRelease(BTN_SELECT);
      delay(150);
      break;
    }
    delay(50);
    yield();
  }
}

void launchSettingsItem(int index) {
  if (index == 3) {
    returnToMainMenu();
    return;
  }

  feature_active = true;
  feature_exit_requested = false;

  switch (index) {
    case 0: brightnessControlLoop(); break;
    case 1: screenTimeoutLoop(); break;
    case 2: displayDeviceInfo(); break;
    default: break;
  }

  in_sub_menu = true;
  is_main_menu = false;
  submenu_initialized = false;
  feature_active = false;
  feature_exit_requested = false;
  wakeBacklight();
  displaySubmenu();
  delay(200);
}

void handleSettingsSubmenuButtons() {
  handleSubmenuUpDown();

  if (isButtonPressed(BTN_SELECT)) {
    wakeBacklight();
    delay(200);
    launchSettingsItem(current_submenu_index);
    return;
  }

  int touched = checkSubmenuTouch();
  if (touched >= 0) {
    launchSettingsItem(touched);
  }
}

// ==================== TOOLS / IR / ABOUT ====================

void launchToolsItem(int index) {
  switch (index) {
    case 0: runFeature(Terminal::terminalSetup, Terminal::terminalLoop); break;
    case 1: runFeature(FirmwareUpdate::updateSetup, FirmwareUpdate::updateLoop); break;
    case 2: returnToMainMenu(); break;
    default: break;
  }
}

void handleToolsSubmenuButtons() {
  handleSubmenuUpDown();

  if (isButtonPressed(BTN_SELECT)) {
    wakeBacklight();
    delay(200);
    launchToolsItem(current_submenu_index);
    return;
  }

  int touched = checkSubmenuTouch();
  if (touched >= 0) {
    launchToolsItem(touched);
  }
}

void launchIRItem(int index) {
  switch (index) {
    case 0: runFeature(nullptr, nullptr); break;  // Coming soon
    case 1: runFeature(nullptr, nullptr); break;  // Coming soon
    case 2: returnToMainMenu(); break;
    default: break;
  }
}

void handleIRSubmenuButtons() {
  handleSubmenuUpDown();

  if (isButtonPressed(BTN_SELECT)) {
    wakeBacklight();
    delay(200);
    launchIRItem(current_submenu_index);
    return;
  }

  int touched = checkSubmenuTouch();
  if (touched >= 0) {
    launchIRItem(touched);
  }
}

void handleAboutPage() {
  if (!about_drawn) {
    tft.setTextColor(ORANGE, TFT_BLACK);
    tft.setTextSize(1);
    tft.setTextFont(2);

    tft.setCursor(10, 90);
    tft.println("[About This Project]");

    int lineHeight = 30;
    int text_x = 10;
    int text_y = 130;
    tft.setCursor(text_x, text_y);
    tft.println("- ESP32-DIV v2.5.0");
    text_y += lineHeight;
    tft.setCursor(text_x, text_y);
    tft.println("- HaleHound Edition");
    text_y += lineHeight;
    tft.setCursor(text_x, text_y);
    tft.println("- By: JMFH");
    text_y += lineHeight;
    tft.setCursor(text_x, text_y);
    tft.println("- Original: CiferTech");
    text_y += lineHeight;
    tft.setCursor(text_x, text_y);
    tft.println("- GitHub: github.com/JesseCHale");

    about_drawn = true;
  }

  handleSubmenuUpDown();

  if (isButtonPressed(BTN_SELECT)) {
    wakeBacklight();
    delay(200);
    if (current_submenu_index == 0) {
      returnToMainMenu();
    }
    return;
  }

  int touched = checkSubmenuTouch();
  if (touched == 0) {
    returnToMainMenu();
  }
}

// ==================== MAIN BUTTON & TOUCH DISPATCHER ====================

void handleButtons() {
  if (in_sub_menu) {
    switch (current_menu_index) {
      case 0: handleWiFiSubmenuButtons(); break;
      case 1: handleBluetoothSubmenuButtons(); break;
      case 2: handleNRFSubmenuButtons(); break;
      case 3: handleSubGHzSubmenuButtons(); break;
      case 4: handleIRSubmenuButtons(); break;
      case 5: handleToolsSubmenuButtons(); break;
      case 6: handleSettingsSubmenuButtons(); break;
      case 7: handleAboutPage(); break;
      default: break;
    }
    return;
  }

  if (isButtonPressed(BTN_UP) && !is_main_menu) {
    current_menu_index--;
    if (current_menu_index < 0) {
      current_menu_index = NUM_MENU_ITEMS - 1;
    }
    wakeBacklight();
    displayMenu();
    delay(200);
  }

  if (isButtonPressed(BTN_DOWN) && !is_main_menu) {
    current_menu_index++;
    if (current_menu_index >= NUM_MENU_ITEMS) {
      current_menu_index = 0;
    }
    wakeBacklight();
    displayMenu();
    delay(200);
  }

  if (isButtonPressed(BTN_LEFT) && !is_main_menu) {
    int row = current_menu_index % 4;
    if (current_menu_index >= 4) {
      current_menu_index = row;
    } else if (current_menu_index == 0) {
      current_menu_index = 3;
    } else {
      current_menu_index = row - 1;
    }
    wakeBacklight();
    displayMenu();
    delay(200);
  }

  if (isButtonPressed(BTN_RIGHT) && !is_main_menu) {
    int row = current_menu_index % 4;
    if (current_menu_index < 4) {
      current_menu_index = row + 4;
    } else if (current_menu_index == 7) {
      current_menu_index = 0;
    } else {
      current_menu_index = row + 5;
    }
    wakeBacklight();
    displayMenu();
    delay(200);
  }

  if (isButtonPressed(BTN_SELECT)) {
    wakeBacklight();
    updateActiveSubmenu();
    waitButtonRelease(BTN_SELECT);
    delay(150);

    if (active_submenu_items && active_submenu_size > 0) {
      current_submenu_index = 0;
      in_sub_menu = true;
      submenu_initialized = false;
      displaySubmenu();
    }
  }

  static unsigned long lastTouchTime = 0;
  const unsigned long touchFeedbackDelay = 100;

  if (ts.touched() && !feature_active && (millis() - lastTouchTime >= touchFeedbackDelay)) {
    lastTouchTime = millis();
    TS_Point p = ts.getPoint();
    delay(10);

    int x = ::map(p.x, TS_MINX, TS_MAXX, 0, 239);
    int y = ::map(p.y, TS_MAXY, TS_MINY, 0, 319);

    for (int i = 0; i < NUM_MENU_ITEMS; i++) {
      int column = i / 4;
      int row = i % 4;
      int x_position = (column == 0) ? X_OFFSET_LEFT : X_OFFSET_RIGHT;
      int y_position = Y_START + row * Y_SPACING;

      int button_x1 = x_position;
      int button_y1 = y_position;
      int button_x2 = x_position + 100;
      int button_y2 = y_position + 60;

      if (x >= button_x1 && x <= button_x2 && y >= button_y1 && y <= button_y2) {
        current_menu_index = i;
        wakeBacklight();
        displayMenu();

        unsigned long startTime = millis();
        while (ts.touched() && (millis() - startTime < touchFeedbackDelay)) {
          delay(10);
          yield();
        }

        if (ts.touched()) {
          updateActiveSubmenu();
          if (active_submenu_items && active_submenu_size > 0) {
            current_submenu_index = 0;
            in_sub_menu = true;
            submenu_initialized = false;
            displaySubmenu();
          }
        }
        delay(200);
        break;
      }
    }
  }
}

// ==================== SETUP & LOOP ====================

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n[BOOT] ESP32-DIV v2.5.0 HaleHound (ESP32-S3) starting...");

#if BACKLIGHT_PIN >= 0
  pinMode(BACKLIGHT_PIN, OUTPUT);
  setBacklight(brightness_level);
  Serial.printf("[BOOT] Backlight ON (GPIO %d)\n", BACKLIGHT_PIN);
#endif

  Serial.println("[BOOT] Initializing TFT...");
  tft.init();
  tft.setRotation(2);
  tft.fillScreen(TFT_BLACK);

  Serial.println("[BOOT] Initializing Touchscreen...");
  setupTouchscreen();

  loading(100, ORANGE, 0, 0, 2, true);
  tft.fillScreen(TFT_BLACK);
  displayLogo(HALEHOUND_MAGENTA, 3500);

  Serial.printf("[BOOT] Initializing I2C (SDA=%d, SCL=%d) and PCF8574 (0x%02X)...\n",
                I2C_SDA_PIN, I2C_SCL_PIN, PCF_ADDR);
  for (int pin = 0; pin < 8; pin++) {
  pcf.pinMode(pin, INPUT_PULLUP);
}
pcf.begin();

  Wire.beginTransmission(PCF_ADDR);
  pcf_available = (Wire.endTransmission() == 0);

  if (pcf_available) {
    Serial.println("[BOOT] PCF8574 detected.");
    for (int pin = 0; pin < 8; pin++) {
      Serial.print("Button ");
      Serial.print(pin);
      Serial.print(": ");
      Serial.println(pcf.digitalRead(pin) ? "Released" : "Pressed");
    }
  } else {
    Serial.printf("[WARN] PCF8574 NOT detected at 0x%02X! Physical buttons disabled so menu won't lock up.\n", PCF_ADDR);
    scanI2CBus();
  }

  Serial.println("[BOOT] Drawing main menu...");
  displayMenu();

  currentBatteryVoltage = safeReadBatteryVoltage();
  drawStatusBar(currentBatteryVoltage, false);
  last_interaction_time = millis();
  Serial.println("[BOOT] Ready.");
}

void loop() {
  handleButtons();
  manageBacklight();
  updateStatusBar();
}