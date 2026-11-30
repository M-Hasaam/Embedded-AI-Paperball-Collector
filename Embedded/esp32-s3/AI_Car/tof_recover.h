// Getting the gripper's VL53L0X going again after it was unplugged and plugged back in while the car runs. A sensor set up
// while its plug still made poor contact reported "ready" and then showed nothing in range until the board was reset: the
// library does not check that its settings arrived, and readings that keep coming never caused another start-up.
// No Arduino code here: tests/tof_recover_test.cpp checks it.
#pragma once

constexpr unsigned long TOF_SETTLE_MS = 1000;          // a sensor must have answered this long, without a miss, to be set up
constexpr unsigned long TOF_BLIND_FIRST_MS = 10000;    // nothing in view this long, standing still: start it again ...
constexpr unsigned long TOF_BLIND_MAX_MS = 300000;     // ... waiting twice as long each further time, up to this (an empty view is normal)

// A missing sensor is asked for several times a second; it is ready to be set up once it has answered every time for a while.
struct TofSettle {
  bool answering = false;
  unsigned long since = 0;

  constexpr void reset() { answering = false; }

  constexpr bool steady(bool answers, unsigned long now) {
    if (!answers) { answering = false; return false; }
    if (!answering) { answering = true; since = now; }
    return now - since >= TOF_SETTLE_MS;
  }
};

// What the library's start-up leaves in the sensor when every setting arrived: register 0x01 (which measuring steps run),
// register 0x0A (signal a new measurement) and the signal rate limit in million counts a second.
constexpr bool tofSettingsArrived(unsigned char sequence, unsigned char newSampleSignal, float signalLimit) {
  return sequence == 0xE8 && newSampleSignal == 0x04 && signalLimit > 0.24f && signalLimit < 0.26f;
}

// A sensor that shows nothing in range for a long time may have started badly. Asked with every reading; true = start it again.
// An empty view still gives a stray reading in range now and then (at the far end of the range, one or two at a time), so the
// sensor counts as seeing something only after several in a row.
constexpr int TOF_SEES_IN_A_ROW = 5;                   // half a second of readings

struct TofBlind {
  unsigned long since = 0;
  unsigned long wait = TOF_BLIND_FIRST_MS;
  int inARow = 0;                                      // readings in range one after another

  constexpr void started(unsigned long now) { since = now; inARow = 0; }     // after every start-up (the wait is kept)

  // inRange: this reading is in range. still: neither the wheels nor the arm are moving.
  constexpr bool restartDue(bool inRange, bool still, unsigned long now) {
    inARow = !inRange ? 0 : inARow < TOF_SEES_IN_A_ROW ? inARow + 1 : inARow;
    if (inARow >= TOF_SEES_IN_A_ROW) { since = now; wait = TOF_BLIND_FIRST_MS; return false; }
    if (!still) { since = now; return false; }
    if (inRange) return false;
    if (now - since < wait) return false;
    since = now;
    wait = wait * 2 < TOF_BLIND_MAX_MS ? wait * 2 : TOF_BLIND_MAX_MS;
    return true;
  }
};
