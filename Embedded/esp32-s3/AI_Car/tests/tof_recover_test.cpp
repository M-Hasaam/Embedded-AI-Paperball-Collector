// Checks of tof_recover.h. They run while compiling (static_assert), so no board is needed: any C++17 compiler will do, e.g.
// the ESP32 one:   xtensa-esp32s3-elf-g++ -std=gnu++17 -fsyntax-only tests/tof_recover_test.cpp
// (The Arduino IDE does not build this folder.)
#include "../tof_recover.h"

// -- a sensor that has just been plugged in: it must answer steadily before it is set up --
constexpr bool steadyAfter(unsigned long ms) {
  TofSettle s;
  bool ready = false;
  for (unsigned long t = 5000; t <= 5000 + ms; t += 250) ready = s.steady(true, t);
  return ready;
}
static_assert(!steadyAfter(0), "the first answer is not enough");
static_assert(!steadyAfter(750), "nor is less than a second of answers");
static_assert(steadyAfter(1000), "a second of answers is");

constexpr bool looseContactStartsAgain() {
  TofSettle s;
  s.steady(true, 0);
  s.steady(true, 750);
  s.steady(false, 1000);                                   // the plug lost contact
  bool early = s.steady(true, 1250) || s.steady(true, 2000);
  return !early && s.steady(true, 2250);
}
static_assert(looseContactStartsAgain(), "a missed answer starts the second again");

constexpr bool resetForgets() {
  TofSettle s;
  s.steady(true, 0);
  s.reset();
  return !s.steady(true, 5000);
}
static_assert(resetForgets(), "reset() starts afresh (a drive in between: nothing was probed)");

// -- did the sensor's settings arrive? what the library leaves behind after a good start-up --
static_assert(tofSettingsArrived(0xE8, 0x04, 0.25f), "a good start-up");
static_assert(!tofSettingsArrived(0xFF, 0x04, 0.25f), "the last sequence setting was lost");
static_assert(!tofSettingsArrived(0xE8, 0x00, 0.25f), "the new-measurement signal was not set up");
static_assert(!tofSettingsArrived(0xE8, 0x04, 0.0f), "the signal limit was lost");

// -- a sensor that shows nothing: restarted now and then while the car stands still --
// How many restarts are asked for while a car stands still seeing nothing, from 0 to `ms`, ten readings a second.
constexpr int restarts(unsigned long ms) {
  TofBlind b;
  b.started(0);
  int n = 0;
  for (unsigned long t = 100; t <= ms; t += 100)
    if (b.restartDue(false, true, t)) { n++; b.started(t); }
  return n;
}
static_assert(restarts(9900) == 0, "not before ten seconds");
static_assert(restarts(10000) == 1, "once after ten seconds");
static_assert(restarts(29900) == 1, "the next wait is twice as long");
static_assert(restarts(30000) == 2, "... so the second comes 20 s later");
static_assert(restarts(70000) == 3, "... and the third 40 s after that");
static_assert(restarts(310000) == 5, "10, 30, 70, 150, 310 s");
static_assert(restarts(910000) == 7, "never further apart than five minutes: 610 and 910 s");

constexpr bool movingPutsItOff() {
  TofBlind b;
  b.started(0);
  b.restartDue(false, true, 9000);
  b.restartDue(false, false, 9500);                        // the car or the arm moves
  return !b.restartDue(false, true, 19400) && b.restartDue(false, true, 19500);
}
static_assert(movingPutsItOff(), "it takes ten seconds standing still, in one piece");

constexpr bool seeingSomethingStartsOver() {
  TofBlind b;
  b.started(0);
  bool first = b.restartDue(false, true, 10000);
  b.started(10000);
  for (unsigned long t = 12000; t <= 12400; t += 100) b.restartDue(true, true, t);     // five in a row: it works
  return first && !b.restartDue(false, true, 22300) && b.restartDue(false, true, 22400);
}
static_assert(seeingSomethingStartsOver(), "after it has seen something the wait is ten seconds again");

// An empty view with a stray reading now and then (on the car: 1175-1200 mm, the far end of the range, one or two at a time)
// from 0 to `ms`: `strays` readings in range every 3 s.
constexpr int restartsWithStrays(unsigned long ms, int strays) {
  TofBlind b;
  b.started(0);
  int n = 0;
  for (unsigned long t = 100; t <= ms; t += 100)
    if (b.restartDue((t % 3000) < 100u * strays, true, t)) { n++; b.started(t); }
  return n;
}
static_assert(restartsWithStrays(320000, 1) == restarts(320000), "a stray reading changes nothing");     // (0.1 s of slack)
static_assert(restartsWithStrays(320000, 4) == restarts(320000), "nor do four in a row");                 // (0.4 s)
static_assert(restartsWithStrays(310000, 5) == 0, "five in a row every 3 s: the sensor plainly works");

constexpr bool noRestartOnAReadingInRange() {
  TofBlind b;
  b.started(0);
  return !b.restartDue(true, true, 10000) && b.restartDue(false, true, 10100);
}
static_assert(noRestartOnAReadingInRange(), "it is never restarted on a reading that is in range");
