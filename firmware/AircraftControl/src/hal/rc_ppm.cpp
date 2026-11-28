#include "rc_ppm.h"

namespace hal {

namespace {
const uint8_t kMaxCh = 8;
volatile uint16_t gCh[kMaxCh];
volatile uint8_t gIndex = 0;
volatile uint32_t gLastEdgeUs = 0;
volatile uint32_t gLastFrameMs = 0;
volatile uint8_t gGoodChannels = 0;

#if defined(ARDUINO_ARCH_ESP32)
void IRAM_ATTR onEdge() {
#else
void onEdge() {
#endif
  const uint32_t now = micros();
  const uint32_t w = now - gLastEdgeUs;
  gLastEdgeUs = now;
  if (w > 3000) {  // sync gap between frames
    if (gIndex >= 4) {
      gGoodChannels = gIndex;
      gLastFrameMs = millis();
    }
    gIndex = 0;
  } else if (gIndex < kMaxCh) {
    if (w >= 800 && w <= 2200) gCh[gIndex] = static_cast<uint16_t>(w);
    gIndex = gIndex + 1;
  }
}
}  // namespace

void RcPpm::begin(int pin) {
  pin_ = pin;
  if (pin_ < 0) return;
  for (uint8_t i = 0; i < kMaxCh; ++i) gCh[i] = 1500;
  pinMode(pin_, INPUT);
  attachInterrupt(digitalPinToInterrupt(pin_), onEdge, RISING);
}

bool RcPpm::read(uint16_t* channels, uint8_t count) {
  if (pin_ < 0) return false;
  noInterrupts();
  const uint32_t last = gLastFrameMs;
  const uint8_t good = gGoodChannels;
  for (uint8_t i = 0; i < count && i < kMaxCh; ++i) channels[i] = gCh[i];
  interrupts();
  return last != 0 && (millis() - last) < 100 && good >= 5;
}

}  // namespace hal
