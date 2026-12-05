// Which encoder pulses are real. A sensor sitting on a slot edge or a disturbed wire gives bursts far faster than a wheel can
// turn, or pulses while no motor has power. No Arduino code here.
#pragma once

// The car does about 71 cm/s at 100% (measured), 0.55 cm a pulse: a pulse every 7.8 ms. This allows nearly twice that.
constexpr unsigned long MIN_PULSE_GAP_US = 4000;
constexpr unsigned long COAST_MS = 1500;           // the car may roll on this long after the motors are switched off

// gapUs: since the last counted pulse. powered: a motor is on. offMs: for how long all have been off. countIdle: testing by
// hand, count with the motors off too.
__attribute__((always_inline)) constexpr inline bool pulseIsReal(unsigned long gapUs, bool powered, unsigned long offMs,
                                                                 bool countIdle) {
  return gapUs >= MIN_PULSE_GAP_US && (powered || countIdle || offMs <= COAST_MS);
}

static_assert(pulseIsReal(7800, true, 0, false), "a pulse at full speed counts");
static_assert(!pulseIsReal(500, true, 0, false), "a burst does not");
static_assert(pulseIsReal(20000, false, 800, false), "rolling on counts");
static_assert(!pulseIsReal(20000, false, 5000, false), "standing with no power does not");
static_assert(pulseIsReal(20000, false, 5000, true), "unless it is being tested by hand");
