#include "Touchscreen.h"
#include <TFT_eSPI.h>

extern TFT_eSPI tft;

SPIClass &touchscreenSPI = tft.getSPIinstance();
XPT2046_Touchscreen ts(XPT2046_CS, XPT2046_IRQ);

bool feature_active = false;

void setupTouchscreen() {
  pinMode(XPT2046_CS, OUTPUT);
  digitalWrite(XPT2046_CS, HIGH);

  touchscreenSPI.begin(XPT2046_CLK, XPT2046_MISO, XPT2046_MOSI, -1);
  ts.begin(touchscreenSPI);
  ts.setRotation(0);
}