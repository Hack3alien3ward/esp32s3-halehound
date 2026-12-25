#ifndef TOUCHSCREEN_H
#define TOUCHSCREEN_H

#include <Arduino.h>
#include <SPI.h>
#include <XPT2046_Touchscreen.h>

// ESP32-DIV v2 (ESP32-S3) XPT2046 Touch Pins (shared SPI bus with ILI9341 TFT)
#define XPT2046_CS    18
#define XPT2046_IRQ   255   // Not connected on ESP32-DIV v2 (255 = polling mode)
#define XPT2046_MOSI  35
#define XPT2046_MISO  37
#define XPT2046_CLK   36

extern SPIClass &touchscreenSPI;
extern XPT2046_Touchscreen ts;

#define TS_MINX 300
#define TS_MAXX 3800
#define TS_MINY 300
#define TS_MAXY 3800
#define DISPLAY_WIDTH  240
#define DISPLAY_HEIGHT 320

extern bool feature_active;

void setupTouchscreen();

#endif