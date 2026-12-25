#include "utils.h"
#include "shared.h"
#include "icon.h"
#include "Touchscreen.h"
#include <WiFi.h>  // For WiFi.RSSI() and WiFi.status()

// ==================== ESP32-DIV v2 (ESP32-S3) PIN CONFIG ====================
// CRITICAL ON ESP32-S3:
//   - Classic ESP32 used GPIO 36 for battery ADC, but on ESP32-DIV v2 (ESP32-S3)
//     GPIO 36 is TFT_SCLK (and is NOT an ADC pin on S3!). Reading ADC on GPIO 36
//     can blank/freeze the TFT display.
//   - ESP32-S3 ADC1 pins are GPIOs 1-10. ESP32-DIV v2 battery divider is GPIO 2.
#ifndef BATTERY_ADC_PIN
  #define BATTERY_ADC_PIN 2
#endif

#ifndef SD_CS_PIN
  #define SD_CS_PIN 10
#endif
// ============================================================================


/*
 * Notification
 */

bool notificationVisible = true;
int notifX, notifY, notifWidth, notifHeight;
int closeButtonX, closeButtonY, closeButtonSize = 15;
int okButtonX, okButtonY, okButtonWidth = 60, okButtonHeight = 20;

void showNotification(const char* title, const char* message) {
    notifWidth = 200;
    notifHeight = 80;
    notifX = (240 - notifWidth) / 2;
    notifY = (320 - notifHeight) / 2;

    tft.fillRect(notifX, notifY, notifWidth, notifHeight, LIGHT_GRAY);
    tft.fillRect(notifX, notifY, notifWidth, 20, BLUE);

    tft.setTextColor(WHITE);
    tft.setTextSize(1);
    tft.setCursor(notifX + 5, notifY + 5);
    tft.print(title);

    closeButtonX = notifX + notifWidth - closeButtonSize - 5;
    closeButtonY = notifY + 2;
    tft.fillRect(closeButtonX, closeButtonY, closeButtonSize, closeButtonSize, RED);
    tft.setTextColor(WHITE);
    tft.setCursor(closeButtonX + 5, closeButtonY + 4);
    tft.print("X");

    int messageBoxX = notifX + 5;
    int messageBoxY = notifY + 25;
    int messageBoxWidth = notifWidth - 10;
    int messageBoxHeight = notifHeight - 45;

    tft.fillRect(messageBoxX, messageBoxY, messageBoxWidth, messageBoxHeight, WHITE);
    tft.setTextColor(BLACK);
    printWrappedText(messageBoxX + 2, messageBoxY + 5, messageBoxWidth + 2, message);

    okButtonX = notifX + (notifWidth - okButtonWidth) / 2;
    okButtonY = notifY + notifHeight - 25;

    tft.fillRect(okButtonX, okButtonY, okButtonWidth, okButtonHeight, GRAY);
    tft.drawRect(okButtonX, okButtonY, okButtonWidth, okButtonHeight, DARK_GRAY);
    tft.drawLine(okButtonX, okButtonY, okButtonX + okButtonWidth, okButtonY, WHITE);
    tft.drawLine(okButtonX, okButtonY, okButtonX, okButtonY + okButtonHeight, WHITE);

    tft.setTextColor(BLACK);
    tft.setCursor(okButtonX + 20, okButtonY + 5);
    tft.print("OK");

    notificationVisible = true;
}

void hideNotification() {
    tft.fillRect(notifX, notifY, notifWidth, notifHeight, BLACK);
    notificationVisible = false;
}

void printWrappedText(int x, int y, int maxWidth, const char* text) {
    String message = text;
    int cursorX = x, cursorY = y;

    while (message.length() > 0) {
        int lineEnd = message.length();

        while (lineEnd > 1 && tft.textWidth(message.substring(0, lineEnd)) > maxWidth) {
            lineEnd--;
        }

        if (lineEnd < (int)message.length()) {
            int lastSpace = message.substring(0, lineEnd).lastIndexOf(' ');
            if (lastSpace > 0) lineEnd = lastSpace;
        }

        tft.setCursor(cursorX, cursorY);
        tft.print(message.substring(0, lineEnd));

        message = message.substring(lineEnd);
        message.trim();

        cursorY += 15;
    }
}


/*
 * StatusBar
 */

unsigned long lastStatusBarUpdate = 0;
const int STATUS_BAR_UPDATE_INTERVAL = 1000;
float lastBatteryVoltage = 0.0;

float readBatteryVoltage() {
    static bool adcInitialized = false;
    static unsigned long lastDebugPrint = 0;

    if (!adcInitialized) {
        analogSetPinAttenuation(BATTERY_ADC_PIN, ADC_11db);
        adcInitialized = true;
        Serial.printf("[BATTERY] ADC initialized on GPIO%d with 11dB attenuation\n", BATTERY_ADC_PIN);
    }

    const int sampleCount = 16;
    uint32_t sum = 0;

    for (int i = 0; i < sampleCount; i++) {
        sum += analogReadMilliVolts(BATTERY_ADC_PIN);
        delayMicroseconds(500);
    }

    float avgMv = (float)sum / sampleCount;
    // 2:1 voltage divider -> multiply by 2 to get actual battery voltage
    float voltage = (avgMv / 1000.0f) * 2.0f;

    if (millis() - lastDebugPrint > 5000) {
        Serial.printf("[BATTERY] GPIO%d Raw mV: %.1f, Voltage: %.2fV\n", BATTERY_ADC_PIN, avgMv, voltage);
        lastDebugPrint = millis();
    }

    return voltage;
}

float readInternalTemperature() {
    return temperatureRead();
}

bool isSDCardAvailable() {
    return SD.begin(SD_CS_PIN);
}

void drawStatusBar(float batteryVoltage, bool forceUpdate) {
    (void)batteryVoltage;  // Always read fresh ADC value below
    static int lastBatteryPercentage = -1;
    static int lastWiFiStrength = -1;

    float freshVoltage = readBatteryVoltage();
    int batteryPercentage = map((int)(freshVoltage * 100), 300, 420, 0, 100);
    batteryPercentage = constrain(batteryPercentage, 0, 100);

    int wifiStrength = 0;
    wifi_mode_t wifiMode = WiFi.getMode();

    if (WiFi.status() == WL_CONNECTED) {
        int rssi = WiFi.RSSI();
        wifiStrength = constrain(map(rssi, -100, -30, 0, 100), 0, 100);
    } else if (wifiMode == WIFI_AP || wifiMode == WIFI_AP_STA) {
        wifiStrength = 100;
    }

    float internalTemp = readInternalTemperature();
    bool sdAvailable = false;

    if (batteryPercentage != lastBatteryPercentage || wifiStrength != lastWiFiStrength || forceUpdate) {
        int statusBarH = 20;
        int x = 7;
        int y = 4;

        tft.fillRect(0, 0, tft.width(), statusBarH, DARK_GRAY);

        // Battery icon
        tft.drawRoundRect(x, y, 22, 10, 2, SHREDDY_TEAL);
        tft.fillRect(x + 22, y + 3, 2, 4, SHREDDY_TEAL);

        int batteryLevelWidth = map(batteryPercentage, 0, 100, 0, 20);
        uint16_t batteryColor = (batteryPercentage > 20) ? GREEN : RED;
        tft.fillRoundRect(x + 2, y + 2, batteryLevelWidth, 6, 1, batteryColor);

        // Battery percentage
        tft.setCursor(x + 30, y + 2);
        tft.setTextColor(GREEN, DARK_GRAY);
        tft.setTextFont(1);
        tft.setTextSize(1);
        tft.print(String(batteryPercentage) + "%");

        // Wi-Fi signal bars
        int wifiX = 180;
        int wifiY = y + 11;
        for (int i = 0; i < 4; i++) {
            int signalBarH = (i + 1) * 3;
            int barWidth = 4;
            int barX = wifiX + i * 6;
            if (wifiStrength > i * 25) {
                tft.fillRoundRect(barX, wifiY - signalBarH, barWidth, signalBarH, 1, GREEN);
            } else {
                tft.drawRoundRect(barX, wifiY - signalBarH, barWidth, signalBarH, 1, SHREDDY_TEAL);
            }
        }

        // Temperature indicator
        if (internalTemp >= 55) {
            tft.drawBitmap(203, y - 3, bitmap_icon_temp, 16, 16, RED);
        } else if (internalTemp >= 50) {
            tft.drawBitmap(203, y - 3, bitmap_icon_temp, 16, 16, ORANGE);
        } else {
            tft.drawBitmap(203, y - 3, bitmap_icon_temp, 16, 16, HALEHOUND_CYAN);
        }

        // SD Card icon
        if (sdAvailable) {
            tft.drawBitmap(220, y - 3, bitmap_icon_sdcard, 16, 16, GREEN);
        } else {
            tft.drawBitmap(220, y - 3, bitmap_icon_nullsdcard, 16, 16, RED);
        }

        lastBatteryPercentage = batteryPercentage;
        lastWiFiStrength = wifiStrength;
    }
}

void updateStatusBar() {
    unsigned long currentMillis = millis();

    if (currentMillis - lastStatusBarUpdate > STATUS_BAR_UPDATE_INTERVAL) {
        float batteryVoltage = readBatteryVoltage();

        if (abs(batteryVoltage - lastBatteryVoltage) > 0.05f || lastBatteryVoltage == 0.0f) {
            drawStatusBar(batteryVoltage);
            lastBatteryVoltage = batteryVoltage;
        }

        lastStatusBarUpdate = currentMillis;
    }
}


/*
 * Loading
 */

void loading(int frameDelay, uint16_t color, int16_t x, int16_t y, int repeats, bool center) {
    (void)color;
    int16_t bitmapWidth = 100;
    int16_t bitmapHeight = 120;
    int16_t logoX = x;
    int16_t logoY = y;
    int16_t screenWidth = tft.width();
    int16_t screenHeight = tft.height();

    if (center) {
        logoX = (screenWidth - bitmapWidth) / 2;
        logoY = (screenHeight - bitmapHeight) / 2 - 25;
    }

    const unsigned char* bitmaps[] = {
        bitmap_icon_skull_loading_1,
        bitmap_icon_skull_loading_2,
        bitmap_icon_skull_loading_3,
        bitmap_icon_skull_loading_4,
        bitmap_icon_skull_loading_5,
        bitmap_icon_skull_loading_6,
        bitmap_icon_skull_loading_7,
        bitmap_icon_skull_loading_8,
        bitmap_icon_skull_loading_9,
        bitmap_icon_skull_loading_10
    };
    const int numFrames = 10;

    uint16_t colors[] = {HALEHOUND_MAGENTA, HALEHOUND_CYAN};

    for (int r = 0; r < repeats; r++) {
        for (int i = 0; i < numFrames; i++) {
            uint16_t frameColor = colors[i % 2];

            tft.fillRect(logoX, logoY, bitmapWidth, bitmapHeight + 40, TFT_BLACK);
            tft.drawBitmap(logoX, logoY, bitmaps[i], bitmapWidth, bitmapHeight, frameColor);

            if (center) {
                tft.setTextFont(4);
                tft.setTextSize(1);
                tft.setTextColor(frameColor, TFT_BLACK);

                const char* text = "HALEHOUND";
                int16_t textW = tft.textWidth(text);
                int16_t textX = (screenWidth - textW) / 2;
                int16_t textY = logoY + bitmapHeight + 10;

                tft.setCursor(textX, textY);
                tft.print(text);
            }

            delay(frameDelay);
        }
    }
}


/*
 * Display Logo
 */

void displayLogo(uint16_t color, int displayTime) {
    (void)color;
    int16_t screenWidth = tft.width();

    tft.fillScreen(TFT_BLACK);
    tft.drawBitmap(0, 0, bitmap_halehound_splash, HALEHOUND_SPLASH_WIDTH, HALEHOUND_SPLASH_HEIGHT, GRAY);

    tft.setTextColor(HALEHOUND_MAGENTA);

    tft.setTextFont(4);
    tft.setTextSize(1);
    String title = "ESP32-DIV";
    int16_t titleWidth = tft.textWidth(title);
    tft.setCursor((screenWidth - titleWidth) / 2, 255);
    tft.print(title);

    tft.setTextFont(2);
    String version = "v2.5.0 - HaleHound Edition";
    int16_t versionWidth = tft.textWidth(version);
    tft.setCursor((screenWidth - versionWidth) / 2, 285);
    tft.print(version);

    tft.setTextFont(2);
    String credit = "By: JMFH";
    int16_t creditWidth = tft.textWidth(credit);
    tft.setCursor((screenWidth - creditWidth) / 2, 303);
    tft.print(credit);

    Serial.println("==========================================");
    Serial.println("ESP32-DIV v2.5.0 - HaleHound Edition      ");
    Serial.println("Developed by: HaleHound (JMFH)            ");
    Serial.println("Original by:  CiferTech                   ");
    Serial.println("GitHub:       github.com/JesseCHale       ");
    Serial.println("==========================================");

    delay(displayTime);
}


/*
 * Terminal
 */

namespace Terminal {

static constexpr int TEXT_HEIGHT = 16;
static constexpr int BOT_FIXED_AREA = 0;
static constexpr int TOP_FIXED_AREA = 86;
static constexpr int TERM_WIDTH = 240;
static constexpr int TERM_HEIGHT = 320;

static bool uiDrawn = false;

uint16_t yStart = TOP_FIXED_AREA;
uint16_t yArea = TERM_HEIGHT - TOP_FIXED_AREA - BOT_FIXED_AREA;
uint16_t yDraw = TERM_HEIGHT - BOT_FIXED_AREA - TEXT_HEIGHT;

uint16_t xPos = 0;

byte data = 0;

boolean change_colour = 1;
boolean selected = 1;
boolean terminalActive = true;

int blank[19];

long baudRates[] = {9600, 19200, 38400, 57600, 115200};
byte baudIndex = 0;

void runUI() {
    static constexpr int STATUS_BAR_Y_OFFSET = 20;
    static constexpr int STATUS_BAR_HEIGHT = 16;
    static constexpr int ICON_SIZE = 16;
    static constexpr int ICON_NUM = 3;

    static int iconX[ICON_NUM] = {210, 170, 10};
    static int iconY = STATUS_BAR_Y_OFFSET;

    static const unsigned char* icons[ICON_NUM] = {
        bitmap_icon_sort_up_plus,
        bitmap_icon_power,
        bitmap_icon_go_back
    };

    if (!uiDrawn) {
        tft.drawLine(0, 19, 240, 19, SHREDDY_TEAL);
        tft.fillRect(0, STATUS_BAR_Y_OFFSET, TERM_WIDTH, STATUS_BAR_HEIGHT, DARK_GRAY);

        for (int i = 0; i < ICON_NUM; i++) {
            if (icons[i] != NULL) {
                tft.drawBitmap(iconX[i], iconY, icons[i], ICON_SIZE, ICON_SIZE, SHREDDY_TEAL);
            }
        }
        tft.drawLine(0, STATUS_BAR_Y_OFFSET + STATUS_BAR_HEIGHT, TERM_WIDTH, STATUS_BAR_Y_OFFSET + STATUS_BAR_HEIGHT, ORANGE);
        uiDrawn = true;
    }

    static unsigned long lastAnimationTime = 0;
    static int animationState = 0;
    static int activeIcon = -1;

    if (animationState > 0 && millis() - lastAnimationTime >= 150) {
        if (animationState == 1) {
            tft.drawBitmap(iconX[activeIcon], iconY, icons[activeIcon], ICON_SIZE, ICON_SIZE, SHREDDY_TEAL);
            animationState = 2;

            switch (activeIcon) {
                case 0:
                    if (terminalActive) {
                        terminalActive = false;
                    } else {
                        baudIndex = (baudIndex + 1) % 5;
                        Serial.end();
                        delay(100);
                        Serial.begin(baudRates[baudIndex]);
                        tft.fillRect(0, 37, TERM_WIDTH, 16, ORANGE);
                        tft.setTextColor(TFT_BLACK, ORANGE);
                        String baudMsg = " Serial Terminal - " + String(baudRates[baudIndex]) + " baud ";
                        tft.drawCentreString(baudMsg, TERM_WIDTH / 2, 37, 2);
                        delay(10);
                    }
                    break;
                case 1:
                    delay(10);
                    tft.fillRect(0, 37, TERM_WIDTH, 16, ORANGE);
                    tft.setTextColor(TFT_BLACK, ORANGE);
                    tft.drawCentreString(" Serial Terminal Active ", TERM_WIDTH / 2, 37, 2);
                    terminalActive = true;
                    break;
                case 2:
                    feature_exit_requested = true;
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
            int x = ::map(p.x, TS_MINX, TS_MAXX, 0, TERM_WIDTH - 1);
            int y = ::map(p.y, TS_MAXY, TS_MINY, 0, TERM_HEIGHT - 1);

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

void scrollAddress(uint16_t vsp) {
    tft.writecommand(ILI9341_VSCRSADD);
    tft.writedata(vsp >> 8);
    tft.writedata(vsp);
}

int scroll_line() {
    int yTemp = yStart;
    tft.fillRect(0, yStart, blank[(yStart - TOP_FIXED_AREA) / TEXT_HEIGHT], TEXT_HEIGHT, TFT_BLACK);

    yStart += TEXT_HEIGHT;
    if (yStart >= TERM_HEIGHT - BOT_FIXED_AREA) {
        yStart = TOP_FIXED_AREA + (yStart - TERM_HEIGHT + BOT_FIXED_AREA);
    }
    scrollAddress(yStart);
    delay(1);
    return yTemp;
}

void setupScrollArea(uint16_t tfa, uint16_t bfa) {
    tft.writecommand(ILI9341_VSCRDEF);
    tft.writedata(tfa >> 8);
    tft.writedata(tfa);
    tft.writedata((TERM_HEIGHT - tfa - bfa) >> 8);
    tft.writedata(TERM_HEIGHT - tfa - bfa);
    tft.writedata(bfa >> 8);
    tft.writedata(bfa);
}

void terminalSetup() {
    setupTouchscreen();
    tft.fillScreen(TFT_BLACK);

    tft.fillRect(0, 37, TERM_WIDTH, 16, ORANGE);
    tft.setTextColor(TFT_BLACK, ORANGE);
    String baudMsg = " Serial Terminal - " + String(baudRates[baudIndex]) + " baud ";
    tft.drawCentreString(baudMsg, TERM_WIDTH / 2, 37, 2);

    float currentBatteryVoltage = readBatteryVoltage();
    drawStatusBar(currentBatteryVoltage, false);

    uiDrawn = false;

    Serial.begin(baudRates[baudIndex]);
    setupScrollArea(TOP_FIXED_AREA, BOT_FIXED_AREA);

    for (byte i = 0; i < 19; i++) blank[i] = 0;
}

void terminalLoop() {
    runUI();

    if (terminalActive) {
        byte charCount = 0;
        while (Serial.available() && charCount < 10) {
            data = Serial.read();
            if (data == '\r' || xPos > 231) {
                xPos = 0;
                yDraw = scroll_line();
            }
            if (data > 31 && data < 128) {
                xPos += tft.drawChar(data, xPos, yDraw, 2);
                blank[(18 + (yStart - TOP_FIXED_AREA) / TEXT_HEIGHT) % 19] = xPos;
            }
            charCount++;
        }
    }
}

}  // namespace Terminal