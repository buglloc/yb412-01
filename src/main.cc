#include <Arduino.h>

#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/sleep.h>

#include "em4100.hpp"

#ifndef TAG_CUSTOMER_CODE
#error "TAG_CUSTOMER_CODE must be defined in platformio.ini"
#endif

#ifndef TAG_SERIAL_NUMBER
#error "TAG_SERIAL_NUMBER must be defined in platformio.ini"
#endif

/*
Hardware, ATtiny412:
  - PA2 / physical pin 5 -> FIELD_IN, digital input without internal pull-up
  - PA3 / physical pin 7 -> MOD_OUT, active-high
  - PA7 / physical pin 3 -> STATUS_LED, active-high PWM output
*/

namespace {

namespace tag_cfg {
// EM4100/EM-Marine compatible 40-bit payload.
constexpr uint8_t kCustomerCode = static_cast<uint8_t>(TAG_CUSTOMER_CODE);
constexpr uint32_t kSerialNumber = static_cast<uint32_t>(TAG_SERIAL_NUMBER);
static_assert(TAG_CUSTOMER_CODE >= 0 && TAG_CUSTOMER_CODE <= UINT8_MAX);
static_assert(TAG_SERIAL_NUMBER >= 0 && TAG_SERIAL_NUMBER <= UINT32_MAX);
} // namespace tag_cfg

namespace pin_cfg {
constexpr uint8_t kModOutMask = PIN3_bm;
constexpr uint8_t kFieldInMask = PIN2_bm;
constexpr uint8_t kStatusLedMask = PIN7_bm;
} // namespace pin_cfg

namespace field_cfg {
constexpr uint8_t kSamples = 32;
constexpr uint8_t kMinHighSamples = 24;
constexpr uint8_t kSampleMicros = 50;
constexpr uint8_t kBoundarySamples = 4;
constexpr uint8_t kMinBoundaryHighSamples = 3;
constexpr uint8_t kBoundarySampleMicros = 32;
constexpr uint8_t kMaxConsecutiveMisses = 2;
static_assert(kMinHighSamples <= kSamples);
static_assert(kMinBoundaryHighSamples <= kBoundarySamples);
static_assert(kMaxConsecutiveMisses > 0);
} // namespace field_cfg

namespace modulation_cfg {
constexpr uint16_t kHalfBitMicros = 256; // RF/64 at 125 kHz
static_assert((field_cfg::kBoundarySamples - 1U) * field_cfg::kBoundarySampleMicros < kHalfBitMicros,
              "Boundary field sampling must finish before the next half-bit interrupt");
constexpr uint32_t kHalfBitTimerTickNumerator = F_CPU * static_cast<uint32_t>(kHalfBitMicros);
static_assert((kHalfBitTimerTickNumerator % 1000000UL) == 0,
              "F_CPU must produce an integral 256 us TCB period");
constexpr uint32_t kHalfBitTimerTicks = kHalfBitTimerTickNumerator / 1000000UL;
static_assert(kHalfBitTimerTicks > 0);
static_assert(kHalfBitTimerTicks <= (static_cast<uint32_t>(UINT16_MAX) + 1UL));
constexpr uint16_t kHalfBitTimerTop = static_cast<uint16_t>(kHalfBitTimerTicks - 1UL);
} // namespace modulation_cfg

namespace led_cfg {
constexpr uint8_t kPwmTop = 254;
constexpr uint8_t kPwmClockSelect = TCA_SPLIT_CLKSEL_DIV16_gc;
constexpr uint8_t kTcaPortmuxMask = PORTMUX_TCA00_bm; // TCA0 WO0 on PA7 for ATtiny412.
constexpr uint8_t kTcaOutputEnableMask = TCA_SPLIT_LCMP0EN_bm;
constexpr uint8_t kStartDuty = 4;
constexpr uint8_t kMinDuty = 3;
constexpr uint8_t kMaxDuty = 28;
constexpr uint8_t kDutyStep = 2;
constexpr uint8_t kFramesPerStep = 1;
constexpr uint8_t kFadeOutDutyStep = 2;
constexpr uint16_t kFadeOutStepDelayMicros = 6000;
static_assert(kMinDuty <= kStartDuty);
static_assert(kStartDuty <= kMaxDuty);
static_assert(kMaxDuty <= kPwmTop);
static_assert(kDutyStep > 0);
static_assert(kFramesPerStep > 0);
static_assert(kFadeOutDutyStep > 0);
} // namespace led_cfg

struct RuntimeState
{
  bool transmitting;
  uint8_t fieldMisses;
};

constexpr em4100::Frame kFrame = em4100::buildFrame(tag_cfg::kCustomerCode, tag_cfg::kSerialNumber);
RuntimeState g_runtime = {};

namespace status_led {

struct LedState
{
  uint8_t duty;
  uint8_t frameTicks;
  int8_t dutyDirection;
  bool active;
};

volatile LedState g_state = {};

void routeTcaToLedPin()
{
#if defined(PORTMUX_TCAROUTEA)
  PORTMUX.TCAROUTEA = (PORTMUX.TCAROUTEA & ~led_cfg::kTcaPortmuxMask) | led_cfg::kTcaPortmuxMask;
#elif defined(PORTMUX_CTRLC)
  PORTMUX.CTRLC = (PORTMUX.CTRLC & ~led_cfg::kTcaPortmuxMask) | led_cfg::kTcaPortmuxMask;
#endif
}

void setDuty(uint8_t duty)
{
  TCA0.SPLIT.LCMP0 = duty;
  if (duty == 0) {
    TCA0.SPLIT.CTRLB &= ~led_cfg::kTcaOutputEnableMask;
    VPORTA.OUT &= ~pin_cfg::kStatusLedMask;
  } else {
    TCA0.SPLIT.CTRLB |= led_cfg::kTcaOutputEnableMask;
  }
}

void configure()
{
  VPORTA.OUT &= ~pin_cfg::kStatusLedMask;
  VPORTA.DIR |= pin_cfg::kStatusLedMask;
  PORTA.PIN7CTRL = PORT_ISC_INPUT_DISABLE_gc;

  routeTcaToLedPin();
  TCA0.SPLIT.CTRLA = 0;
  TCA0.SPLIT.CTRLB = 0;
  TCA0.SPLIT.CTRLD = TCA_SPLIT_SPLITM_bm;
  TCA0.SPLIT.INTCTRL = 0;
  TCA0.SPLIT.INTFLAGS = TCA_SPLIT_LUNF_bm | TCA_SPLIT_HUNF_bm;
  TCA0.SPLIT.LPER = led_cfg::kPwmTop;
  TCA0.SPLIT.HPER = led_cfg::kPwmTop;
  setDuty(0);
}

void start()
{
  g_state.duty = led_cfg::kStartDuty;
  g_state.frameTicks = 0;
  g_state.dutyDirection = 1;
  g_state.active = true;

  TCA0.SPLIT.CTRLA = led_cfg::kPwmClockSelect | TCA_SPLIT_ENABLE_bm;
  setDuty(led_cfg::kStartDuty);
}

void stop()
{
  setDuty(0);
  TCA0.SPLIT.CTRLA = 0;
  g_state.duty = 0;
  g_state.frameTicks = 0;
  g_state.dutyDirection = 1;
  g_state.active = false;
}

void fadeOutAndStop()
{
  if (!g_state.active) {
    stop();
    return;
  }

  g_state.active = false;
  uint8_t duty = g_state.duty;

  while (duty > 0) {
    duty = duty > led_cfg::kFadeOutDutyStep ? duty - led_cfg::kFadeOutDutyStep : 0;
    setDuty(duty);

    if (duty > 0) {
      delayMicroseconds(led_cfg::kFadeOutStepDelayMicros);
    }
  }

  TCA0.SPLIT.CTRLA = 0;
  g_state.duty = 0;
  g_state.frameTicks = 0;
  g_state.dutyDirection = 1;
}

void handleFrameTick()
{
  if (!g_state.active) {
    return;
  }

  ++g_state.frameTicks;
  if (g_state.frameTicks < led_cfg::kFramesPerStep) {
    return;
  }
  g_state.frameTicks = 0;

  int16_t nextDuty =
      static_cast<int16_t>(g_state.duty) + static_cast<int16_t>(g_state.dutyDirection) * led_cfg::kDutyStep;
  if (nextDuty >= led_cfg::kMaxDuty) {
    nextDuty = led_cfg::kMaxDuty;
    g_state.dutyDirection = -1;
  } else if (nextDuty <= led_cfg::kMinDuty) {
    nextDuty = led_cfg::kMinDuty;
    g_state.dutyDirection = 1;
  }

  g_state.duty = static_cast<uint8_t>(nextDuty);
  setDuty(g_state.duty);
}

} // namespace status_led

namespace modulator {

struct ModulatorState
{
  const em4100::Frame *activeFrame;
  uint8_t nextBit;
  uint8_t completedFrames;
  bool nextSecondHalf;
  bool running;
};

volatile ModulatorState g_state = {};

inline void setActive(bool active)
{
  if (active) {
    VPORTA.OUT |= pin_cfg::kModOutMask;
  } else {
    VPORTA.OUT &= ~pin_cfg::kModOutMask;
  }
}

void configureOutput()
{
  VPORTA.DIR |= pin_cfg::kModOutMask;
  setActive(false);
}

void configureTimer()
{
  TCB0.CTRLA = 0;
  TCB0.CTRLB = TCB_CNTMODE_INT_gc;
  TCB0.EVCTRL = 0;
  TCB0.CCMP = modulation_cfg::kHalfBitTimerTop;
  TCB0.CNT = 0;
  TCB0.INTCTRL = 0;
  TCB0.INTFLAGS = TCB_CAPT_bm;
}

void stopTimer()
{
  TCB0.CTRLA = 0;
  TCB0.INTCTRL = 0;
  TCB0.INTFLAGS = TCB_CAPT_bm;
  setActive(false);
  g_state.running = false;
}

void setManchesterHalf(bool bit, bool secondHalf)
{
  // Validated against the reader: 1 is low-to-high, 0 is high-to-low.
  setActive(secondHalf ? bit : !bit);
}

void advanceManchesterHalf()
{
  const em4100::Frame *frame = g_state.activeFrame;
  const bool bit = frame->getBit(g_state.nextBit);
  setManchesterHalf(bit, g_state.nextSecondHalf);

  if (g_state.nextSecondHalf) {
    g_state.nextSecondHalf = false;
    ++g_state.nextBit;

    if (g_state.nextBit >= em4100::kFrameBits) {
      g_state.nextBit = 0;
      status_led::handleFrameTick();
      if (g_state.completedFrames < UINT8_MAX) {
        ++g_state.completedFrames;
      }
    }
  } else {
    g_state.nextSecondHalf = true;
  }
}

void idleUntilFrameDone()
{
  set_sleep_mode(SLEEP_MODE_IDLE);

  while (true) {
    cli();
    if (g_state.completedFrames != 0) {
      --g_state.completedFrames;
      sleep_disable();
      sei();
      return;
    }

    sleep_enable();
    sei();
    sleep_cpu();
    sleep_disable();
  }
}

void start(const em4100::Frame &frame)
{
  cli();
  g_state.activeFrame = &frame;
  g_state.nextBit = 0;
  g_state.completedFrames = 0;
  g_state.nextSecondHalf = true;
  g_state.running = true;

  setManchesterHalf(frame.getBit(0), false);
  TCB0.CNT = 0;
  TCB0.INTFLAGS = TCB_CAPT_bm;
  TCB0.INTCTRL = TCB_CAPTEI_bm;
  TCB0.CTRLA = TCB_CLKSEL_CLKDIV1_gc | TCB_ENABLE_bm;
  sei();
}

void waitForFrame()
{
  idleUntilFrameDone();
}

void stop()
{
  cli();
  stopTimer();
  g_state.activeFrame = nullptr;
  g_state.completedFrames = 0;
  sei();
}

void handleTimerInterrupt()
{
  TCB0.INTFLAGS = TCB_CAPT_bm;
  if (g_state.running) {
    advanceManchesterHalf();
  }
}

} // namespace modulator

namespace field {

inline bool readInput()
{
  return (VPORTA.IN & pin_cfg::kFieldInMask) != 0;
}

void configureInput()
{
  VPORTA.DIR &= ~pin_cfg::kFieldInMask;
  PORTA.PIN2CTRL = PORT_ISC_INTDISABLE_gc;
  VPORTA.INTFLAGS = pin_cfg::kFieldInMask;
}

bool isPresent()
{
  uint8_t highSamples = 0;

  for (uint8_t i = 0; i < field_cfg::kSamples; ++i) {
    if (readInput()) {
      ++highSamples;
      if (highSamples >= field_cfg::kMinHighSamples) {
        return true;
      }
    }
    delayMicroseconds(field_cfg::kSampleMicros);
  }

  return false;
}

bool isPresentAtFrameBoundary()
{
  uint8_t highSamples = 0;

  // The EM4100 stop bit (0) followed by the first header bit (1) keeps
  // MOD_OUT inactive for 512 us. Stay in the first part of that valid
  // Manchester interval so sampling cannot add a modulation gap.
  for (uint8_t i = 0; i < field_cfg::kBoundarySamples; ++i) {
    if (readInput()) {
      ++highSamples;
    }

    if ((i + 1U) < field_cfg::kBoundarySamples) {
      delayMicroseconds(field_cfg::kBoundarySampleMicros);
    }
  }

  return highSamples >= field_cfg::kMinBoundaryHighSamples;
}

void enableWakeInterrupt()
{
  // PA2 is fully asynchronous, so rising edge can wake from power-down.
  VPORTA.INTFLAGS = pin_cfg::kFieldInMask;
  PORTA.PIN2CTRL = (PORTA.PIN2CTRL & ~PORT_ISC_gm) | PORT_ISC_RISING_gc;
}

void disableWakeInterrupt()
{
  PORTA.PIN2CTRL &= ~PORT_ISC_gm;
  VPORTA.INTFLAGS = pin_cfg::kFieldInMask;
}

} // namespace field

namespace board_power {

void configureUnusedPins()
{
  PORTA.PIN1CTRL = PORT_ISC_INPUT_DISABLE_gc;
  PORTA.PIN6CTRL = PORT_ISC_INPUT_DISABLE_gc;

#ifdef ADC_ENABLE_bm
  ADC0.CTRLA &= ~ADC_ENABLE_bm;
#endif
}

} // namespace board_power

namespace sleep_control {

void untilFieldHigh()
{
  modulator::setActive(false);

  cli();
  if (field::readInput()) {
    sei();
    return;
  }

  field::enableWakeInterrupt();
  if (field::readInput()) {
    field::disableWakeInterrupt();
    sei();
    return;
  }

  set_sleep_mode(SLEEP_MODE_PWR_DOWN);
  sleep_enable();
#if defined(BODS) && defined(BODSE)
  sleep_bod_disable();
#endif
  sei();
  sleep_cpu();

  cli();
  sleep_disable();
  field::disableWakeInterrupt();
  sei();
}

} // namespace sleep_control

namespace app {

void startTransmitting()
{
  g_runtime.transmitting = true;
  g_runtime.fieldMisses = 0;
  status_led::start();
  modulator::start(kFrame);
}

void stopTransmittingAndSleep()
{
  g_runtime.transmitting = false;
  g_runtime.fieldMisses = 0;
  modulator::stop();
  status_led::fadeOutAndStop();
  sleep_control::untilFieldHigh();
}

void setup()
{
  field::configureInput();
  modulator::configureOutput();
  modulator::configureTimer();
  board_power::configureUnusedPins();
  status_led::configure();
  sei();
}

void loop()
{
  if (!g_runtime.transmitting) {
    if (!field::isPresent()) {
      sleep_control::untilFieldHigh();
      return;
    }

    startTransmitting();
  }

  modulator::waitForFrame();

  if (field::isPresentAtFrameBoundary()) {
    g_runtime.fieldMisses = 0;
    return;
  }

  ++g_runtime.fieldMisses;
  if (g_runtime.fieldMisses < field_cfg::kMaxConsecutiveMisses) {
    return;
  }

  stopTransmittingAndSleep();
}

} // namespace app

} // namespace

ISR(PORTA_PORT_vect)
{
  const uint8_t flags = VPORTA.INTFLAGS;
  VPORTA.INTFLAGS = flags;
  sleep_disable();
}

ISR(TCB0_INT_vect)
{
  modulator::handleTimerInterrupt();
}

void setup()
{
  app::setup();
}

void loop()
{
  app::loop();
}
