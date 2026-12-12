#include "servo_out.h"

namespace hal {

#if defined(ARDUINO_ARCH_ESP32)
// ---------------------------------------------------------------------------
// ESP32: LEDC at 50 Hz with 14-bit resolution (~1.2 us per step).
namespace {
const uint32_t kFreq = 50;
const uint8_t kBits = 14;
const uint32_t kPeriodUs = 1000000UL / kFreq;
uint32_t usToDuty(uint16_t us) {
  return (static_cast<uint32_t>(us) * ((1UL << kBits) - 1)) / kPeriodUs;
}
}  // namespace

void ServoOut::begin(const int8_t pins[kMaxServos],
                     const uint16_t initialUs[kMaxServos]) {
  for (uint8_t i = 0; i < kMaxServos; ++i) {
    pins_[i] = pins[i];
    us_[i] = initialUs[i];
    if (pins_[i] < 0) continue;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcAttach(pins_[i], kFreq, kBits);
#else
    ledcSetup(i, kFreq, kBits);
    ledcAttachPin(pins_[i], i);
#endif
    write(i, us_[i]);
  }
}

void ServoOut::attach(uint8_t ch, int8_t pin, uint16_t us) {
  if (ch >= kMaxServos || pin < 0 || pins_[ch] >= 0) return;
  pins_[ch] = pin;
  us_[ch] = us;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin, kFreq, kBits);
#else
  ledcSetup(ch, kFreq, kBits);
  ledcAttachPin(pin, ch);
#endif
  write(ch, us);
}

void ServoOut::write(uint8_t ch, uint16_t us) {
  if (ch >= kMaxServos || pins_[ch] < 0) return;
  us_[ch] = us;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pins_[ch], usToDuty(us));
#else
  ledcWrite(ch, usToDuty(us));
#endif
}

void SingleServo::begin(int8_t pin, uint16_t initialUs) {
  pin_ = pin;
  if (pin_ < 0) return;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin_, kFreq, kBits);
#else
  ledcSetup(7, kFreq, kBits);  // channel 7: clear of the main outputs (0-4)
  ledcAttachPin(pin_, 7);
#endif
  write(initialUs);
}

void SingleServo::write(uint16_t us) {
  if (pin_ < 0) return;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin_, usToDuty(us));
#else
  ledcWrite(7, usToDuty(us));
#endif
}

#elif defined(ARDUINO_ARCH_AVR)
// ---------------------------------------------------------------------------
// AVR: Timer1 in CTC mode, prescaler 8 -> 0.5 us ticks at 16 MHz. The ISR
// raises one pin at a time, then fills the rest of the 20 ms frame.
namespace {
volatile uint16_t gTicks[kMaxServos];
volatile int8_t gPins[kMaxServos];
volatile int8_t gCurrent = -1;
const uint16_t kFrameTicks = 40000;  // 20 ms
volatile uint16_t gUsedTicks = 0;
}  // namespace

ISR(TIMER1_COMPA_vect) {
  if (gCurrent >= 0 && gPins[gCurrent] >= 0) {
    digitalWrite(gPins[gCurrent], LOW);
  }
  ++gCurrent;
  if (gCurrent < static_cast<int8_t>(kMaxServos)) {
    uint16_t t = gTicks[gCurrent];
    if (gPins[gCurrent] >= 0) digitalWrite(gPins[gCurrent], HIGH);
    else t = 200;
    OCR1A = t;
    gUsedTicks += t;
  } else {
    // Idle until the 20 ms frame is complete.
    uint16_t rest = kFrameTicks > gUsedTicks + 100 ? kFrameTicks - gUsedTicks
                                                   : 100;
    OCR1A = rest;
    gUsedTicks = 0;
    gCurrent = -1;
  }
  TCNT1 = 0;
}

void ServoOut::begin(const int8_t pins[kMaxServos],
                     const uint16_t initialUs[kMaxServos]) {
  for (uint8_t i = 0; i < kMaxServos; ++i) {
    pins_[i] = pins[i];
    us_[i] = initialUs[i];
    gPins[i] = pins[i];
    gTicks[i] = initialUs[i] * 2;
    if (pins[i] >= 0) {
      pinMode(pins[i], OUTPUT);
      digitalWrite(pins[i], LOW);
    }
  }
  noInterrupts();
  TCCR1A = 0;
  TCCR1B = (1 << WGM12) | (1 << CS11);  // CTC, clk/8
  TCNT1 = 0;
  OCR1A = 1000;
  TIFR1 = (1 << OCF1A);
  TIMSK1 |= (1 << OCIE1A);
  interrupts();
}

void ServoOut::attach(uint8_t ch, int8_t pin, uint16_t us) {
  if (ch >= kMaxServos || pin < 0 || pins_[ch] >= 0) return;
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  write(ch, us);
  noInterrupts();
  pins_[ch] = pin;
  gPins[ch] = pin;
  interrupts();
}

void ServoOut::write(uint8_t ch, uint16_t us) {
  if (ch >= kMaxServos) return;
  if (us < 800) us = 800;
  if (us > 2200) us = 2200;
  us_[ch] = us;
  noInterrupts();
  gTicks[ch] = us * 2;
  interrupts();
}

#else
// ---------------------------------------------------------------------------
// Any other Arduino architecture (RP2040, nRF52/mbed, SAMD, megaAVR...):
// use the standard Servo library. Compile-tested only on ESP32 and AVR.
}  // namespace hal
#include <Servo.h>
namespace hal {
namespace {
Servo gServo[kMaxServos];
}

void ServoOut::begin(const int8_t pins[kMaxServos],
                     const uint16_t initialUs[kMaxServos]) {
  for (uint8_t i = 0; i < kMaxServos; ++i) {
    pins_[i] = pins[i];
    us_[i] = initialUs[i];
    if (pins_[i] < 0) continue;
    gServo[i].attach(pins_[i], 800, 2200);
    gServo[i].writeMicroseconds(initialUs[i]);
  }
}

void ServoOut::attach(uint8_t ch, int8_t pin, uint16_t us) {
  if (ch >= kMaxServos || pin < 0 || pins_[ch] >= 0) return;
  pins_[ch] = pin;
  us_[ch] = us;
  gServo[ch].attach(pin, 800, 2200);
  gServo[ch].writeMicroseconds(us);
}

void ServoOut::write(uint8_t ch, uint16_t us) {
  if (ch >= kMaxServos || pins_[ch] < 0) return;
  us_[ch] = us;
  gServo[ch].writeMicroseconds(us);
}
#endif

}  // namespace hal
