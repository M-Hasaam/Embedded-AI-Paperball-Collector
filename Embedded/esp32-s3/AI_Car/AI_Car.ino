#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <string.h>
#include <Wire.h>
#include <VL53L0X.h>   // Arduino library "VL53L0X" by Pololu (Library Manager)
#include <math.h>
#include "gyro_still.h" // decides from the readings whether the car really stands still (for the gyro's zero point)
#include "drive_wheels.h"
#include "encoder_filter.h" // how far a straight drive has gone when the two wheel counts differ
#include "tof_recover.h" // getting the gripper's distance sensor going again after a loose plug

// HC-SR04 ultrasonic sensor pins.
// The sensor is powered from the S3's 3V3 pin (on the converter's 5V it sent the S3 into a brownout restart loop
// at power-on), so ECHO is 3.3V and goes straight to the pin. If you power it from 5V again, put a divider on ECHO
// (1k in series, 2k to GND): the S3 pins are not 5V tolerant.
const int TRIG_PIN = 1;   // moved from GPIO 10 to the header with the MPU (TX/RX side of the board)
const int ECHO_PIN = 2;   // moved from GPIO 11

// Active buzzer: + to BUZZER_PIN, - to GND. Beeps while an obstacle is closer than BUZZER_ON_CM.
// (An active buzzer has its own tone generator; all 8 PWM channels are already used by wheels and servos.)
const int BUZZER_PIN = 14;
const float BUZZER_ON_CM = 20.0f;                 // alarm starts below this distance
const float BUZZER_OFF_CM = 23.0f;                // alarm stops above this (gap avoids flicker at the limit)
// A single false short echo (noise on the ECHO line, a stray reflection) used to start the alarm with nothing in front of the
// car. Now a reading below the sensor's 2 cm minimum counts as noise, the distance used is the median of the last three
// readings, and the alarm needs BUZZER_CONFIRM close readings in a row.
const float SENSOR_MIN_CM = 2.0f;
const int BUZZER_CONFIRM = 2;
const unsigned long BUZZER_BEEP_MS = 120;         // beep on / off time while alarming

const char* DISTANCE_CHAR_UUID = "11223344-5566-7788-99AA-BBCCDDEEFF00";
const unsigned long DISTANCE_INTERVAL_MS = 100;   // time between distance readings
const unsigned long ECHO_TIMEOUT_US = 25000;      // ~4.3 m max range

// MPU-6050 (I2C). AD0 -> GND gives address 0x68.
const int MPU_SDA_PIN = 41;
const int MPU_SCL_PIN = 42;
const uint8_t MPU_ADDR = 0x68;
const unsigned long MPU_READ_INTERVAL_MS = 20;    // sensor read / filter update
const unsigned long MPU_NOTIFY_INTERVAL_MS = 40;  // BLE + Serial output (25 Hz: fresh heading for gyro-controlled turns)
const float MPU_FILTER_ALPHA = 0.98f;             // complementary filter: gyro vs accel weight
const float MPU_GYRO_LSB_PER_DPS = 65.5f;         // gyro range +-500 deg/s
const float MPU_YAW_DEADBAND_DPS = 0.3f;          // ignore tiny gyro noise so heading doesn't creep
const int MPU_CAL_SAMPLES = 200;                  // gyro offset calibration (keep the car still)
// A calibration made while the car moves is refused. And with the motors off and the wheels not turning, every window of
// MPU_STILL_WINDOW readings that is steady (see gyro_still.h) shows the true zero: if the stored one is missing or more than a
// degree per second off, it is replaced. So a bad start corrects itself once the car is left alone.
const int MPU_STILL_WINDOW = 100;                 // readings (2 s at 50 Hz)
// The gyro's zero point drifts as the chip warms up, so a heading calibrated at power-on creeps while the car stands still
// (a few degrees a minute). While the car is certainly still (no motor command, no turn, wheels not turning, gyro quiet) the
// heading is frozen and the zero point is re-learned slowly. A real rotation (> MPU_STILL_DPS) always counts.
const float MPU_STILL_DPS = 2.0f;                 // quieter than this (after the zero correction) can be "still"
const unsigned long MPU_STILL_MS = 400;           // ... for this long, with the wheels not turning
const float MPU_STILL_BIAS_ALPHA = 0.004f;        // zero-point learning per sample while still (time constant about 5 s)
const float MPU_STILL_FREEZE_DPS = 1.0f;          // while still, a rate below this is not added to the heading
const char* MPU_CHAR_UUID = "22334455-6677-8899-AABB-CCDDEEFF0011";

// VL53L0X time-of-flight sensor in the gripper (GY-VL53L0X board, I2C address 0x29). It has its own I2C bus (Wire1) on two
// other pins, so a bad wire or a loose connector on the moving arm cannot stop the MPU-6050 bus. Wire VIN -> 3V3, GND -> GND,
// SDA -> TOF_SDA_PIN, SCL -> TOF_SCL_PIN (the board has pull-up resistors); leave XSHUT and GPIO1 unconnected.
const int TOF_SDA_PIN = 39;
const int TOF_SCL_PIN = 40;
const unsigned long TOF_INTERVAL_MS = 100;        // time between readings sent to the PC (the sensor itself measures every 50 ms)
const unsigned long TOF_STALL_MS = 1000;          // no new measurement for this long = the sensor froze: restart it
const uint16_t TOF_MAX_MM = 1200;                // farther than this (or no echo) is sent as -1
const char* TOF_CHAR_UUID = "55667788-99AA-BBCC-DDEE-FF0011223344";

// Built-in RGB status LED (GPIO 48 on most ESP32-S3 boards; if your board shows no colour, its LED is on another pin).
void statusLed(uint8_t r, uint8_t g, uint8_t b) {
#ifdef RGB_BUILTIN
  neopixelWrite(RGB_BUILTIN, r, g, b);
#endif
}

// Start-up step marker kept in RTC memory (survives a brownout/crash reset), so the next boot can show on the LED
// how far the previous start-up got. Steps: 1 motors, 2 sensor pins, 3 encoders, 4 MPU, 5 BLE init,
// 6 GATT service, 7 advertising started (setup finished), 8 main loop running, 9 servos started.
#define BOOT_MAGIC 0xB007CAFEu
RTC_NOINIT_ATTR uint32_t bootMagic;
RTC_NOINIT_ATTR uint8_t bootStage;
void markStage(uint8_t step) {
  bootMagic = BOOT_MAGIC;
  bootStage = step;
  Serial.printf("Start-up step %d done\n", step);   // on the serial port too: the last one printed before a restart is where it died
}
const unsigned long RADIO_SETTLE_MS = 500;       // the 3V3 rail rests this long before the Bluetooth radio starts: a brownout restart
//                                                  (red light, 4 yellow flashes) happened right there, on the radio's current burst

BLEServer* pServer = nullptr;
BLECharacteristic* pCharacteristic = nullptr;
BLECharacteristic* pDistanceCharacteristic = nullptr;
BLECharacteristic* pMpuCharacteristic = nullptr;
BLECharacteristic* pTofCharacteristic = nullptr;

VL53L0X tof;
bool tofOk = false;
unsigned long lastTofRead = 0, lastTofRetry = 0, lastTofGood = 0;   // lastTofGood: when the sensor last gave a new measurement
unsigned long lastTofProbe = 0;                                      // when a missing sensor was last asked for
TofSettle tofSettle;                                                 // a missing sensor must answer steadily before it is set up
TofBlind tofBlind;                                                   // a sensor that shows nothing for long is started again

bool deviceConnected = false;
unsigned long lastDistanceRead = 0;
bool distanceAlarm = false;                       // true while an obstacle is too close

bool mpuOk = false;
float mpuPitch = 0, mpuRoll = 0;                  // degrees
float mpuYaw = 0;                                 // heading change in degrees, + = counter-clockwise from above
float gyroBiasX = 0, gyroBiasY = 0, gyroBiasZ = 0; // deg/s measured while still
bool gyroZeroKnown = false;                       // false until a calibration from a still car has been accepted
GyroStill stillWatch;                             // the readings since the car was last driven or its wheels turned
volatile bool mpuCalRequested = false;
volatile bool mpuYawResetRequested = false;
float mpuAx = 0, mpuAy = 0, mpuAz = 0;            // g
float mpuGx = 0, mpuGy = 0, mpuGz = 0;            // deg/s
unsigned long lastMpuRead = 0, lastMpuNotify = 0, lastMpuMicros = 0, lastMpuRetry = 0;

const int IN1 = 4;
const int IN2 = 5;
const int IN3 = 6;
const int IN4 = 7;

// Keep the existing wheel mapping unchanged.
const int LU = IN2;
const int LD = IN1;
const int RU = IN3;
const int RD = IN4;

// Wheel encoders (VCC -> 3V3, GND, D0 -> pin; A0 left unconnected).
const int ENCODER_LEFT_PIN = 8;
const int ENCODER_RIGHT_PIN = 3;   // GPIO 3 is a strapping pin: if the board fails to boot, move this wire

// Set these two to match your hardware (distance and speed depend on them).
const int ENCODER_SLOTS_PER_REV = 40;             // 40 pulses per turn (checked: 5 hand turns = 199-201 pulses on each wheel)
const float WHEEL_DIAMETER_CM = 7.0f;             // measured; 100 cm of travel gives about 182-186 pulses = 0.55 cm per pulse
const float ENCODER_CM_PER_TICK = 3.14159265f * WHEEL_DIAMETER_CM / ENCODER_SLOTS_PER_REV;
const unsigned long ENCODER_NOTIFY_INTERVAL_MS = 200;
const char* ENCODER_CHAR_UUID = "33445566-7788-99AA-BBCC-DDEEFF001122";

BLECharacteristic* pEncoderCharacteristic = nullptr;
BLECharacteristic* pServoStatusCharacteristic = nullptr;
const char* SERVO_STATUS_CHAR_UUID = "44556677-8899-AABB-CCDD-EEFF00112233";
volatile long encoderLeftTicks = 0, encoderRightTicks = 0;     // signed: + forward, - reverse
volatile int encoderLeftDir = 1, encoderRightDir = 1;          // direction of the last motor command
volatile unsigned long encoderLeftLastUs = 0, encoderRightLastUs = 0;
// Diagnostics (serial only): pulses thrown away by the debounce, and the shortest / longest gap between counted pulses.
// Many rejected pulses on one wheel while driving = electrical noise on that wire. No rejects but a short count = the
// sensor misses slots (a long gap of about twice the normal one marks a missed slot).
volatile unsigned long encoderLeftRejected = 0, encoderRightRejected = 0;
volatile unsigned long encoderLeftMinGapUs = 0xFFFFFFFF, encoderRightMinGapUs = 0xFFFFFFFF;
volatile unsigned long encoderLeftMaxGapUs = 0, encoderRightMaxGapUs = 0;
// Pulse stream (serial only): the exact time (micros) of every counted pulse on each wheel. The interrupt writes them into
// a circular buffer and updatePulseLog sends the new ones every 200 ms; the dashboard's "Pulse chart" draws them live.
const int PULSE_LOG_SIZE = 256;                    // far more than the ~20 pulses per wheel that arrive in 200 ms
uint32_t pulseTimeL[PULSE_LOG_SIZE], pulseTimeR[PULSE_LOG_SIZE];
volatile uint32_t pulseWriteL = 0, pulseWriteR = 0;   // pulses recorded so far; pulse n is stored at n % PULSE_LOG_SIZE
unsigned long lastEncoderNotify = 0;
long lastEncoderLeftTicks = 0, lastEncoderRightTicks = 0;

// What encoder_filter.h needs to know: motors() keeps the first two, command K sets the third.
volatile bool motorsPowered = false;
volatile unsigned long motorsOffMs = 0;
volatile bool countIdlePulses = false;      // K1: count with the motors off too (turning the wheels by hand)

// A single-channel encoder cannot sense direction, so the sign comes from the motor command.
void IRAM_ATTR encoderLeftIsr() {
  unsigned long now = micros();
  unsigned long gap = now - encoderLeftLastUs;
  if (!pulseIsReal(gap, motorsPowered, millis() - motorsOffMs, countIdlePulses)) { encoderLeftRejected++; return; }
  encoderLeftLastUs = now;
  if (gap < encoderLeftMinGapUs) encoderLeftMinGapUs = gap;
  if (gap < 200000UL && gap > encoderLeftMaxGapUs) encoderLeftMaxGapUs = gap;   // ignore the gap after standing still
  pulseTimeL[pulseWriteL % PULSE_LOG_SIZE] = now;
  pulseWriteL++;
  encoderLeftTicks += encoderLeftDir;
}

void IRAM_ATTR encoderRightIsr() {
  unsigned long now = micros();
  unsigned long gap = now - encoderRightLastUs;
  if (!pulseIsReal(gap, motorsPowered, millis() - motorsOffMs, countIdlePulses)) { encoderRightRejected++; return; }
  encoderRightLastUs = now;
  if (gap < encoderRightMinGapUs) encoderRightMinGapUs = gap;
  if (gap < 200000UL && gap > encoderRightMaxGapUs) encoderRightMaxGapUs = gap;
  pulseTimeR[pulseWriteR % PULSE_LOG_SIZE] = now;
  pulseWriteR++;
  encoderRightTicks += encoderRightDir;
}

const int NUM_SERVOS = 4;
// Servo index -> GPIO: 0 gripper (GPIO 15), 1 elbow (GPIO 16), 2 shoulder (GPIO 17), 3 spare "Servo 4" (GPIO 18).
// (The base-rotation servo was removed from the arm, so the indices were renamed to match the wiring.)
const int SERVO_PINS[NUM_SERVOS] = {15, 16, 17, 18};

// Servo PWM: 50 Hz, 14-bit, pulse 500..2400 us (same range as before).
const int SERVO_FREQ_HZ = 50;
const int SERVO_PWM_BITS = 14;
const int SERVO_MIN_US = 500;
const int SERVO_MAX_US = 2400;

// The servos do NOT move at power-up: their signal pins stay silent until a servo is commanded for the first time
// (see attachServo). That keeps the arm still when the board restarts, avoids a sudden jump to a default angle, and
// keeps the servo signal wires quiet while the radio starts (that made the board brown out right at power-on).
bool servoAttached[4] = {false, false, false, false};   // one flag per servo (NUM_SERVOS is declared above)

const int SERVO_ANGLE_MIN[NUM_SERVOS] = {0, 80, 40, 0};         // lowest angle per servo (elbow 80, shoulder 40)
const int SERVO_ANGLE_MAX[NUM_SERVOS] = {180, 180, 170, 180};  // highest angle per servo (gripper 180 with the 2.5:1 gears, shoulder 170)
// These are compiled into the firmware, so they hold after every restart and re-flash. writeServo() clamps to them too.

int clampElbowForShoulder(int angle);   // defined below, with the elbow limit table

void writeServo(int index, int angle) {
  if (!servoAttached[index]) return;
  if (angle < SERVO_ANGLE_MIN[index]) angle = SERVO_ANGLE_MIN[index];   // last line of defence: no path can drive a servo outside its limits
  if (angle > SERVO_ANGLE_MAX[index]) angle = SERVO_ANGLE_MAX[index];
  if (index == 1) angle = clampElbowForShoulder(angle);     // the elbow also has a limit that depends on the shoulder angle (below)
  uint32_t us = SERVO_MIN_US + (uint32_t)angle * (SERVO_MAX_US - SERVO_MIN_US) / 180;
  uint32_t duty = (uint64_t)us * ((1UL << SERVO_PWM_BITS) - 1) / (1000000UL / SERVO_FREQ_HZ);
  ledcWrite(SERVO_PINS[index], duty);
}

// Wheel speed: PWM on the motor-driver pins, one setting for all wheels (command P<0-100>, percent).
const int MOTOR_PINS[4] = {LU, LD, RU, RD};
// Encoder accuracy notes (measured with tape, 100 cm drives): at 1 kHz, and at 5 kHz when a speed remap made 50% run at the
// same speed as 1 kHz did, the right encoder lost about 28-34% of its pulses while the car drove at a medium speed (about
// 40-48 pulses/s, 50% setting). At 100% power, and at 5 kHz / 20 kHz where 50% is slow (about 15 cm/s, the motors need about
// 28% power before they turn), both encoders agree and read within 3-8% of the real distance. Interference on the right
// encoder's signal wire is the likely cause (a 1k + 100 nF filter on the signal evened the wheels out but also ate pulses;
// capacitors across the motors and on the supply changed nothing). So this build trades speed at the low settings for
// accurate distance: 5 kHz, no speed remap.
const int MOTOR_PWM_FREQ_HZ = 5000;
const int MOTOR_PWM_BITS = 8;
const uint32_t MOTOR_PWM_MAX = (1UL << MOTOR_PWM_BITS) - 1;
int motorSpeedPct = 100;    // wheel speed for driving straight (U, D), percent
int turnSpeedPct = 70;      // wheel speed for turning on the spot (L, R), percent
int turnPctNow = -1;        // power override while a closed-loop turn (Y command) is running, -1 = use turnSpeedPct
bool turnActive = false;    // a closed-loop turn on the gyro is running (see updateTurn)
int drivePctNow = -1;       // power override while a drive by encoder distance (M command, see updateDrive) runs, -1 = use motorSpeedPct
int motorState[4] = {0, 0, 0, 0};  // last requested direction (1 = on) for LU, LD, RU, RD

// Straight-drive assist (see updateStraightAssist): power scale of each side, 1.0 = full. The faster side is
// reduced so both sides keep the same speed. Command G<mode>: bit 0 (1) = gyro heading hold, bit 1 (2) = encoder
// matching, so G0 = off, G1 = gyro, G2 = encoders, G3 = both (the two errors are averaged).
int straightMode = 0;
float leftScale = 1.0f, rightScale = 1.0f;

// Start-up angle of each servo: {gripper, elbow, shoulder, servo 4}. The elbow (servo 1) starts at 120: at 90 it
// hits the ultrasonic sensor.
#define SERVO_DEFAULTS {90, 120, 90, 90}
const int SERVO_DEFAULT_ANGLES[NUM_SERVOS] = SERVO_DEFAULTS;
int currentAngles[NUM_SERVOS] = SERVO_DEFAULTS;
int targetAngles[NUM_SERVOS] = SERVO_DEFAULTS;
const int SERVO_SPEED_DEFAULT = 30;                // deg/s a servo moves at unless a command says otherwise (so nothing is ever instant)
int servoSpeeds[NUM_SERVOS] = {SERVO_SPEED_DEFAULT, SERVO_SPEED_DEFAULT, SERVO_SPEED_DEFAULT, SERVO_SPEED_DEFAULT};  // degrees per second
unsigned long lastServoUpdate[NUM_SERVOS] = {0, 0, 0, 0};
int servoLastDir[NUM_SERVOS] = {0, 0, 0, 0};       // direction of each servo's last step: +1 up, -1 down, 0 none yet
float servoAccum[NUM_SERVOS] = {0, 0, 0, 0};       // degrees still owed from the elapsed time (see updateServos)
const int SERVO_SPEED_MAX = 600;                   // highest speed (deg/s) a command may ask for; the servo itself may be slower
const int SERVO_BACKOFF_DEG = 5;                   // when the overload guard stops a servo, it steps this far back from the load

// ---- Elbow limit that depends on the shoulder angle ----
// The elbow can break if it goes outside this window for the shoulder's angle (measured on the arm; plotted in
// docs/arm-limits). Between two rows the TIGHTER of the two is used: exactly the blue area of that plot. LIMIT_MARGIN can
// keep the elbow further inside; it is 0, so the limits are the measured ones. See elbowWindow(), updateServos(), V / H.
const int GRIPPER = 0, ELBOW = 1, SHOULDER = 2;
const int LIMIT_ROWS = 14;
const int LIMIT_SHOULDER[LIMIT_ROWS]  = {  40,  60,  70,  80,  90, 100, 110, 115, 120, 130, 140, 150, 160, 170};
const int LIMIT_ELBOW_MIN[LIMIT_ROWS] = { 135, 120, 105, 100, 100, 100, 100, 100,  95,  95,  95,  90, 100, 120};
const int LIMIT_ELBOW_MAX[LIMIT_ROWS] = { 180, 180, 180, 180, 180, 180, 180, 180, 180, 170, 170, 160, 150, 145};
const int LIMIT_MARGIN = 0;                        // extra degrees kept inside the table's limits (was 3)
const int LIMIT_LOOKAHEAD = 5;                     // the elbow moves clear of the next few shoulder degrees ahead of the shoulder
int elbowDesired = SERVO_DEFAULT_ANGLES[ELBOW];    // where the elbow was last asked to go; it is pulled into the window while it moves
bool elbowWaiting = false;                         // the elbow was commanded before the shoulder started: it starts right after it
int elbowWaitStart = -1;                           // its start angle while it waits
int elbowWaitSpeed = SERVO_SPEED_DEFAULT;          // and the speed it was asked for
bool shoulderHeld = false;                         // the shoulder is waiting for the elbow to get out of the way
bool elbowLimitBypass = false;                     // command B1: ignore the table above (only the servo's own 80..180 range stays).
                                                   // Never saved: it is off again after every restart and the dashboard sends B0 on connect.

// Allowed elbow range for one shoulder angle.
void elbowWindowAt(int s, int &lo, int &hi) {
  lo = SERVO_ANGLE_MIN[ELBOW];
  hi = SERVO_ANGLE_MAX[ELBOW];
  if (elbowLimitBypass) return;                    // the whole servo range, whatever the shoulder does
  if (s < LIMIT_SHOULDER[0]) s = LIMIT_SHOULDER[0];
  if (s > LIMIT_SHOULDER[LIMIT_ROWS - 1]) s = LIMIT_SHOULDER[LIMIT_ROWS - 1];
  for (int k = 0; k < LIMIT_ROWS - 1; k++) {
    if (s < LIMIT_SHOULDER[k] || s > LIMIT_SHOULDER[k + 1]) continue;   // exactly on a row: both neighbouring segments apply
    int segLo = LIMIT_ELBOW_MIN[k] > LIMIT_ELBOW_MIN[k + 1] ? LIMIT_ELBOW_MIN[k] : LIMIT_ELBOW_MIN[k + 1];
    int segHi = LIMIT_ELBOW_MAX[k] < LIMIT_ELBOW_MAX[k + 1] ? LIMIT_ELBOW_MAX[k] : LIMIT_ELBOW_MAX[k + 1];
    if (segLo > lo) lo = segLo;
    if (segHi < hi) hi = segHi;
  }
  if (lo > SERVO_ANGLE_MIN[ELBOW]) lo += LIMIT_MARGIN;
  if (hi < SERVO_ANGLE_MAX[ELBOW]) hi -= LIMIT_MARGIN;
  if (lo > hi) lo = hi = (lo + hi) / 2;
}

// Allowed elbow range for every shoulder angle from sA to sB (inclusive): the part that is allowed all the way.
void elbowWindow(int sA, int sB, int &lo, int &hi) {
  if (sA > sB) { int x = sA; sA = sB; sB = x; }
  elbowWindowAt(sA, lo, hi);
  for (int s = sA + 1; s <= sB; s++) {
    int l, h;
    elbowWindowAt(s, l, h);
    if (l > lo) lo = l;
    if (h < hi) hi = h;
  }
  if (lo > hi) lo = hi = (lo + hi) / 2;
}

// The window the elbow has to stay in right now: allowed for the shoulder's current angle and for the next few degrees it is
// about to move through. Also returns the shoulder angle it was worked out for.
void elbowWindowNow(int &sNow, int &lo, int &hi) {
  sNow = servoAttached[SHOULDER] ? currentAngles[SHOULDER] : SERVO_DEFAULT_ANGLES[SHOULDER];
  int sAhead = sNow;
  if (servoAttached[SHOULDER] && targetAngles[SHOULDER] != sNow) {
    int span = abs(targetAngles[SHOULDER] - sNow);
    if (span > LIMIT_LOOKAHEAD) span = LIMIT_LOOKAHEAD;
    sAhead = sNow + (targetAngles[SHOULDER] > sNow ? span : -span);
  }
  elbowWindow(sNow, sAhead, lo, hi);
}

// The angle the elbow limit is holding the elbow at, or -1 while no limit is acting (the asked-for angle is inside the window).
int elbowHeldAngle() {
  if (elbowWaiting || !servoAttached[ELBOW]) return -1;
  int sNow, lo, hi;
  elbowWindowNow(sNow, lo, hi);
  return (elbowDesired < lo || elbowDesired > hi) ? targetAngles[ELBOW] : -1;
}

// Text for the dashboard when a limit is acting (empty when everything is fine). It travels after a ';' in the servo status.
void elbowLimitMessage(char* out, size_t n) {
  out[0] = 0;
  if (elbowWaiting) {
    snprintf(out, n, "ELBOW waits: start the shoulder first (its limit depends on the shoulder angle)");
    return;
  }
  if (!servoAttached[ELBOW]) return;
  if (elbowLimitBypass) {                          // a constant reminder in red on the dashboard while the limit is off
    snprintf(out, n, "ELBOW LIMIT BYPASSED: the shoulder-dependent limit is off (the arm can break)");
    return;
  }
  int sNow, lo, hi;
  elbowWindowNow(sNow, lo, hi);
  if (shoulderHeld) {
    snprintf(out, n, "SHOULDER waits: elbow must move out of the way (allowed %d-%d deg at shoulder %d)", lo, hi, sNow);
  } else if (elbowDesired < lo || elbowDesired > hi) {
    snprintf(out, n, "ELBOW LIMIT: %d deg asked, held at %d (allowed %d-%d deg at shoulder %d)",
             elbowDesired, targetAngles[ELBOW], lo, hi, sNow);
  }
}

// An elbow angle pulled into the window for the shoulder's current angle (its default angle if the shoulder has not started).
int clampElbowForShoulder(int angle) {
  int lo, hi;
  elbowWindowAt(servoAttached[SHOULDER] ? currentAngles[SHOULDER] : SERVO_DEFAULT_ANGLES[SHOULDER], lo, hi);
  return angle < lo ? lo : (angle > hi ? hi : angle);
}

// ---- Servo overload guard (state) ----
// A servo that strains or stalls pulls a lot of current, and its supply voltage dips. Each servo supply goes through a
// 3:1 resistor divider to an ADC pin; updateServoGuard() watches how far the voltage sags below its normal level and
// slows or stops the servos on that supply. Rail 0 = the two MG996R (elbow + shoulder), rail 1 = the SG90 (gripper).
// If nothing is wired to a pin, that rail is simply not guarded.
const int RAIL_PINS[2] = {9, 10};                  // ADC1 pins
const float RAIL_DIVIDER = 3.0f;                   // top = two 9.76k in series, bottom = one 9.76k: the pin sees a third of the rail
                                                   // (about 1.7 V, the middle of the ADC's accurate range; 2:1 read too high)
const int servoRail[NUM_SERVOS] = {1, 0, 0, 0};    // which rail feeds each servo: gripper, elbow, shoulder, servo 4
float sagSlowMv = 250.0f;                          // rail this far below its normal level: move at half speed (command T<slow> <stop>)
float sagStopMv = 400.0f;                          // this far below: stop moving until it recovers
bool servoGuardOn = true;                          // command O1 = guard on, O0 = off (the voltages are still reported)
float railSagMax[2] = {0, 0};                      // largest sag since the last report, so short dips are not missed
unsigned long railStopSince[2] = {0, 0};
const unsigned long SAG_HOLD_MS = 2000;            // stay stopped at least this long
float railV[2] = {0, 0}, railBase[2] = {0, 0};     // smoothed voltage and its normal level, in mV
float railNoise[2] = {0, 0};                       // largest spread (highest - lowest of 9 readings) since the last report, at the rail
bool railPresent[2] = {false, false};
int railState[2] = {0, 0};                         // 0 = ok, 1 = slowed, 2 = stopped
float railSpeedScale[2] = {1.0f, 1.0f};
unsigned long railSagSince[2] = {0, 0}, railStoppedAt[2] = {0, 0};

// Starts the 50 Hz signal for one servo the first time it is commanded. The servo goes straight to that first angle
// (it has no earlier position to move from), and later commands move it gradually at the set speed.
void attachServo(int i, int firstAngle) {
  if (servoAttached[i]) return;
  if (i == ELBOW && !servoAttached[SHOULDER]) {   // the elbow's limit depends on the shoulder, so the shoulder has to start first
    elbowWaiting = true;
    if (elbowWaitStart < 0) elbowWaitStart = firstAngle;   // the first angle wins (the remembered one, if the dashboard sent it)
    Serial.println("Elbow waits: it starts as soon as the shoulder has started (its limit depends on the shoulder angle)");
    return;
  }
  if (i == ELBOW) firstAngle = clampElbowForShoulder(firstAngle);
  if (!ledcAttach(SERVO_PINS[i], SERVO_FREQ_HZ, SERVO_PWM_BITS)) {
    Serial.printf("ERROR: could not attach servo %d on pin %d\n", i, SERVO_PINS[i]);
    return;
  }
  servoAttached[i] = true;
  servoSpeeds[i] = SERVO_SPEED_DEFAULT;     // a freshly started servo always begins at the default speed
  currentAngles[i] = firstAngle;
  targetAngles[i] = firstAngle;
  writeServo(i, firstAngle);
  markStage(9);
  Serial.printf("Servo %d started at %d degrees\n", i, firstAngle);
  if (i == SHOULDER && elbowWaiting) {            // the shoulder is running now: start the elbow that was waiting for it
    elbowWaiting = false;
    attachServo(ELBOW, elbowWaitStart < 0 ? elbowDesired : elbowWaitStart);
    elbowWaitStart = -1;
    servoSpeeds[ELBOW] = elbowWaitSpeed;
  }
}

// Soft start: when the car starts to drive straight (from rest, or after changing direction) the power does not jump to
// the chosen speed: it begins at SOFT_START_MIN of it and rises to 100% over SOFT_START_MS, so the wheels do not spin
// on the floor (spinning wheels count encoder pulses without moving the car). Turns on the spot are not ramped: the
// closed-loop turn (Y) manages its own power.
// Soft stop: the same on the way down. When straight driving is stopped the power falls to 0 over SOFT_STOP_MS instead of
// being cut, so the wheels do not lock and skid. The car counts as stopped at once (the assist, the encoders' direction
// memory and the stop command all see 0); only the PWM output tapers off. Any new motor command ends the taper.
const unsigned long SOFT_START_MS = 400;
const float SOFT_START_MIN = 0.4f;
const unsigned long SOFT_STOP_MS = 250;
int driveSignature = 0;                 // which motor pattern was running at the last motors() call (0 = stopped)
unsigned long driveStartMs = 0;
bool softStartActive = false;
float lastRamp = 1.0f;                  // the start ramp factor applied at the last call (where a soft stop begins from)
bool softStopActive = false;
int softStopPattern[4] = {0, 0, 0, 0};  // the pins that were driving when the stop came
unsigned long softStopStartMs = 0;
float softStopFrom = 1.0f;

void motors(int lu, int ld, int ru, int rd) {
  int previous[4] = {motorState[0], motorState[1], motorState[2], motorState[3]};
  motorState[0] = lu;
  motorState[1] = ld;
  motorState[2] = ru;
  motorState[3] = rd;

  // Remember each side's direction for the encoders (kept while stopped so coasting counts the same way).
  if (lu || ld) encoderLeftDir = lu ? 1 : -1;
  if (ru || rd) encoderRightDir = ru ? 1 : -1;
  bool powered = lu || ld || ru || rd;
  if (!powered && motorsPowered) motorsOffMs = millis();
  motorsPowered = powered;

  bool turning = (lu && rd) || (ld && ru);   // the two sides run in opposite directions: turning on the spot
  int signature = (lu ? 1 : 0) | (ld ? 2 : 0) | (ru ? 4 : 0) | (rd ? 8 : 0);
  if (signature != driveSignature) {         // started, stopped or changed direction (not just a change of power)
    bool wasTurning = (previous[0] && previous[3]) || (previous[1] && previous[2]);
    if (signature == 0 && driveSignature != 0 && !wasTurning) {          // straight driving is being stopped: taper off
      softStopActive = true;
      for (int i = 0; i < 4; i++) softStopPattern[i] = previous[i];
      softStopStartMs = millis();
      softStopFrom = lastRamp;
    } else {
      softStopActive = false;                                            // a new command ends any taper
    }
    driveSignature = signature;
    driveStartMs = millis();
    softStartActive = signature != 0 && !turning;
  }
  float ramp = 1.0f;
  if (softStartActive) {
    unsigned long elapsed = millis() - driveStartMs;
    if (elapsed >= SOFT_START_MS) softStartActive = false;
    else ramp = SOFT_START_MIN + (1.0f - SOFT_START_MIN) * (float)elapsed / (float)SOFT_START_MS;
  }
  lastRamp = ramp;
  float stopRamp = 0.0f;
  if (softStopActive) {
    unsigned long elapsed = millis() - softStopStartMs;
    if (elapsed >= SOFT_STOP_MS) softStopActive = false;
    else stopRamp = softStopFrom * (1.0f - (float)elapsed / (float)SOFT_STOP_MS);
  }

  int pct = turning ? (turnPctNow >= 0 ? turnPctNow : turnSpeedPct) : (drivePctNow >= 0 ? drivePctNow : motorSpeedPct);
  uint32_t duty = MOTOR_PWM_MAX * pct / 100;
  for (int i = 0; i < 4; i++) {
    float scale = (i < 2) ? leftScale : rightScale;  // MOTOR_PINS = {LU, LD, RU, RD}: 0,1 = left side, 2,3 = right
    uint32_t value = 0;
    if (motorState[i]) value = (uint32_t)(duty * scale * ramp);
    else if (softStopActive && softStopPattern[i]) value = (uint32_t)(duty * scale * stopRamp);
    ledcWrite(MOTOR_PINS[i], value);
  }
}

// Called from loop(): while a soft start or soft stop is running, apply the changing power every 20 ms.
void updateSoftStart() {
  static unsigned long last = 0;
  if (!softStartActive && !softStopActive) return;
  unsigned long now = millis();
  if (now - last < 20) return;
  last = now;
  motors(motorState[0], motorState[1], motorState[2], motorState[3]);
}

// ---- Drive by encoder distance: command M<cm> <speed %> ----
// The car counts the wheel encoders itself (no Bluetooth delay, so even a 5 cm drive is exact) and stops where the distance
// says, allowing for the distance it still rolls after the stop command. That allowance is a time at the current speed, learned
// from every drive (one value for the 50% class and one for the 100% class). The encoders are only accurate at 50% and 100%
// power (measured against a tape), which is what the dashboard offers. The drive state goes to the dashboard as the 7th number
// of every encoder reading: 0 idle, 1 driving, 2 stopping (waiting for the car to stand still), 3 failed (stalled or too slow).
const int DRIVE_MIN_PCT = 20;
const float DRIVE_MAX_CM = 300.0f;
int driveState = 0;
float driveTargetCm = 0;                           // + forward, - back
const float DRIVE_SHORT_CM = 15.0f;                // drives shorter than this end while the car is still speeding up (see driveCoastSec)
int driveCls = 1;                                  // coast class of the running drive: +1 from 75% power, +2 for a short drive
long driveStartL = 0, driveStartR = 0;             // encoder ticks when the drive began
float driveLastCm = 0, driveSpeedCmS = 0, driveStopSpeed = 0;
unsigned long driveBeganMs = 0, driveSampleMs = 0, driveProgressMs = 0, driveStillSince = 0, driveStopMs = 0, driveEndMs = 0;
float driveCoastSec[4] = {0.20f, 0.15f, 0.28f, 0.22f};   // how long the car rolls on after the stop command, as a time at its speed
// Four classes: [0] 50% long, [1] 100% long, [2] 50% short, [3] 100% short (first guesses; each drive corrects its own class, kept
// until restart). Short drives get their own values because the speed the car measures lags behind while it is still speeding up,
// which makes it stop a little late: a 5 cm drive needs a longer allowance than a 30 cm drive at the same power.

// Which wheel counter decides a drive when the two differ a lot (command W<trust> <cm> <percent>; the dashboard sends its
// setting on connecting). The right one by default: in the logged drives with a disagreement it was the right one 12 of 15 times.
WheelRule wheelRule = {WHEEL_RIGHT, 4.0f, 15.0f};

void driveWheelCm(float &left, float &right) {     // distance each wheel covered in the direction of the drive
  noInterrupts();
  long l = encoderLeftTicks, r = encoderRightTicks;
  interrupts();
  left = (l - driveStartL) * ENCODER_CM_PER_TICK;
  right = (r - driveStartR) * ENCODER_CM_PER_TICK;
  if (driveTargetCm < 0) {
    left = -left;
    right = -right;
  }
}

int driveSavedMode = 0;                            // the straight-assist setting (G command) to put back when a drive that set its own ends
bool driveModeChanged = false;

void endDrive(int state) {                         // 0 = idle; 3 = failed, which stays reported for a moment so the dashboard sees it
  driveState = state;
  drivePctNow = -1;
  driveEndMs = millis();
  if (driveModeChanged) {
    straightMode = driveSavedMode;
    driveModeChanged = false;
  }
}

// mode: straight-assist setting for this drive only (1 = gyro heading, 2 = encoders, 3 = both, 0 = none); -1 = keep the current one.
void startDrive(float cm, int pct, int mode) {
  if (driveModeChanged) {                          // a drive that is still running set its own mode: put the real one back first
    straightMode = driveSavedMode;
    driveModeChanged = false;
  }
  if (mode >= 0 && mode <= 3) {
    driveSavedMode = straightMode;
    straightMode = mode;
    driveModeChanged = true;
  }
  turnActive = false;                              // a drive takes over from a closed-loop turn
  turnPctNow = -1;
  driveTargetCm = cm;
  drivePctNow = pct;
  driveCls = (pct >= 75 ? 1 : 0) + (fabsf(cm) < DRIVE_SHORT_CM ? 2 : 0);
  noInterrupts();
  driveStartL = encoderLeftTicks;
  driveStartR = encoderRightTicks;
  interrupts();
  driveBeganMs = driveSampleMs = driveProgressMs = millis();
  driveLastCm = 0;
  driveSpeedCmS = 0;
  driveStillSince = 0;
  driveState = 1;
  Serial.printf("Drive %.1f cm at %d%% (coast %.2f s, straight assist %d)\n", cm, pct, driveCoastSec[driveCls], straightMode);
  if (cm > 0) motors(1, 0, 1, 0); else motors(0, 1, 0, 1);
}

void updateDrive() {
  if (driveState == 0) return;
  unsigned long now = millis();
  if (driveState == 3) {
    if (now - driveEndMs > 700) driveState = 0;
    return;
  }
  float dl, dr;
  driveWheelCm(dl, dr);
  // While the wheels agree: speed and arrival are judged from the SLOWER one (an encoder that chatters on a slot edge while
  // the motors start to hum adds ticks without the wheel moving, and must not make a short drive look finished), and the
  // distance covered is their mean. When they differ a lot, the trusted wheel decides both (see drive_wheels.h).
  float done = coveredCm(dl, dr, wheelRule);
  float sure = reachedCm(dl, dr, wheelRule);
  if (now - driveSampleMs >= 100) {                // speed along the drive, smoothed, from the last 100 ms
    float inst = (sure - driveLastCm) / ((now - driveSampleMs) / 1000.0f);
    driveSpeedCmS = 0.5f * driveSpeedCmS + 0.5f * inst;
    if (fabsf(inst) > 0.5f) driveProgressMs = now;
    driveLastCm = sure;
    driveSampleMs = now;
  }
  if (driveState == 1) {
    float remaining = fabsf(driveTargetCm) - sure;
    // never "arrived" in the first 150 ms: the motors have only just started (the soft start begins at 40% power)
    bool arrived = now - driveBeganMs >= 150 && remaining <= (driveSpeedCmS > 0 ? driveSpeedCmS : 0.0f) * driveCoastSec[driveCls];
    bool stalled = now - driveProgressMs > 1500;   // the wheels hum and do not turn
    bool tooSlow = now - driveBeganMs > 3000UL + (unsigned long)(fabsf(driveTargetCm) * 250.0f);   // under 4 cm/s overall
    if (arrived || stalled || tooSlow) {
      driveStopSpeed = driveSpeedCmS;
      driveStopMs = now;
      motors(0, 0, 0, 0);
      Serial.printf("Drive stop command after %lu ms: left %.1f cm, right %.1f cm, speed %.1f cm/s, still to go %.1f cm\n",
                    now - driveBeganMs, dl, dr, driveSpeedCmS, remaining);
      if (arrived) {
        driveState = 2;
        driveStillSince = 0;
      } else {
        Serial.printf("Drive failed: %s (covered %.1f of %.1f cm)\n", stalled ? "the wheels did not move" : "too slow", done, fabsf(driveTargetCm));
        endDrive(3);
      }
    }
    return;
  }
  // state 2: the stop command is out; once the car stands still, learn from the distance it really covered
  if (fabsf(driveSpeedCmS) < 0.5f) {
    if (driveStillSince == 0) driveStillSince = now;
  } else {
    driveStillSince = 0;
  }
  if ((driveStillSince != 0 && now - driveStillSince >= 400) || now - driveStopMs > 3000) {
    float over = done - fabsf(driveTargetCm);      // + = it went past the target
    if (driveStopSpeed > 2.0f) {                   // learn, but never jump: one odd drive must not ruin the next ones
      float step = constrain(0.6f * over / driveStopSpeed, -0.05f, 0.05f);
      driveCoastSec[driveCls] = constrain(driveCoastSec[driveCls] + step, 0.03f, 0.8f);
    }
    Serial.printf("Drive done: asked %.1f cm, covered %.1f cm (%+.1f), left %.1f right %.1f%s, coast class %d now %.2f s\n",
                  fabsf(driveTargetCm), done, over, dl, dr, wheelsDisagree(dl, dr, wheelRule) ? " (wheels disagree)" : "",
                  driveCls, driveCoastSec[driveCls]);
    endDrive(0);
  }
}

void handleCommand(String message) {
  message.trim();
  if (message.length() == 0) return;

  // Motor commands: U, D, L, R, S
  if (message.length() == 1) {
    char command = message.charAt(0);
    Serial.print("Motor command: ");
    Serial.println(command);

    if (command == 'U' || command == 'D' || command == 'L' || command == 'R' || command == 'S') {
      turnActive = false;   // any drive command takes over from a closed-loop turn
      turnPctNow = -1;
      if (driveState == 1 || driveState == 2) endDrive(0);   // ... and from a drive by encoder distance (S stops it)
    }
    switch (command) {
      case 'U': motors(1, 0, 1, 0); break;
      case 'D': motors(0, 1, 0, 1); break;
      case 'L': motors(0, 1, 1, 0); break;
      case 'R': motors(1, 0, 0, 1); break;
      case 'S': motors(0, 0, 0, 0); break;
      case 'Z': mpuYawResetRequested = true; break;  // heading back to 0
      case 'C': mpuCalRequested = true; break;       // re-calibrate gyro (car must be still)
      case 'E':                                      // reset encoder distance to 0
        noInterrupts();
        encoderLeftTicks = 0;
        encoderRightTicks = 0;
        encoderLeftRejected = encoderRightRejected = 0;
        encoderLeftMinGapUs = encoderRightMinGapUs = 0xFFFFFFFF;
        encoderLeftMaxGapUs = encoderRightMaxGapUs = 0;
        interrupts();
        lastEncoderLeftTicks = 0;
        lastEncoderRightTicks = 0;
        break;
      default: Serial.println("Unknown motor command"); break;
    }
    return;
  }

  // Straight-drive assist: G0 = off, G1 = gyro, G2 = encoders, G3 = both.
  if (message.charAt(0) == 'G' && message.length() == 2 && message.charAt(1) >= '0' && message.charAt(1) <= '3') {
    straightMode = message.charAt(1) - '0';
    driveModeChanged = false;                       // your choice stands: a drive that is running does not put the old mode back
    Serial.printf("Straight assist mode %d (1 = gyro, 2 = encoders, 3 = both, 0 = off)\n", straightMode);
    return;
  }

  // Drive by encoder distance: M<cm> <speed %> [<assist>]: cm + forward / - back, up to 300, speed 20..100 (the dashboard offers
  // 50 and 100); assist 0..3 = the straight-assist setting for this drive only (like G), left out = the current G setting.
  if (message.charAt(0) == 'M') {
    float cm = 0;
    int pct = 0, mode = -1;
    int got = sscanf(message.c_str() + 1, "%f %d %d", &cm, &pct, &mode);
    if (got >= 2 && cm != 0 && fabsf(cm) <= DRIVE_MAX_CM && pct >= DRIVE_MIN_PCT && pct <= 100 && (got == 2 || (mode >= 0 && mode <= 3))) {
      startDrive(cm, pct, got == 3 ? mode : -1);
    } else {
      Serial.printf("Bad drive command: %s\n", message.c_str());
    }
    return;
  }

  // Wheel trust: W<trust> <cm> <percent>: trust 0 = always the lower count, 1 = right, 2 = left; the wheels disagree when they
  // are more than <cm> apart and more than <percent> of the larger count.
  if (message.charAt(0) == 'W') {
    int trust = -1, cm = -1, pct = -1;
    if (sscanf(message.c_str(), "W%d %d %d", &trust, &cm, &pct) == 3 && trust >= WHEEL_LOWER && trust <= WHEEL_LEFT &&
        cm >= 1 && cm <= 100 && pct >= 0 && pct <= 100) {
      wheelRule = {trust, (float)cm, (float)pct};
      Serial.printf("Wheel rule: trust %d (0 lower, 1 right, 2 left), disagree beyond %d cm and %d%%\n", trust, cm, pct);
    } else {
      Serial.println("Invalid wheel command. Use: W1 4 15");
    }
    return;
  }

  // Encoder filter bypass: K1 = count pulses with the motors off too (testing by hand), K0 = ignore them (as at start-up).
  if (message.charAt(0) == 'K' && message.length() == 2 && (message.charAt(1) == '0' || message.charAt(1) == '1')) {
    countIdlePulses = (message.charAt(1) == '1');
    Serial.printf("Pulses with the motors off: %s\n", countIdlePulses ? "counted" : "ignored");
    return;
  }

  // Elbow-limit bypass: B1 = ignore the shoulder-dependent elbow limit (the servo's own 80..180 range stays), B0 = limit on.
  if (message.charAt(0) == 'B' && message.length() == 2 && (message.charAt(1) == '0' || message.charAt(1) == '1')) {
    elbowLimitBypass = (message.charAt(1) == '1');
    Serial.printf("Elbow limit: %s\n", elbowLimitBypass ? "BYPASSED (the arm can break)" : "on");
    return;
  }

  // Servo overload guard: O1 = on, O0 = off; T<slow> <stop> = sag thresholds in mV (slow down / stop the servos).
  if (message.charAt(0) == 'O' && message.length() == 2 && (message.charAt(1) == '0' || message.charAt(1) == '1')) {
    servoGuardOn = (message.charAt(1) == '1');
    Serial.printf("Servo overload guard: %s\n", servoGuardOn ? "on" : "off");
    return;
  }
  if (message.charAt(0) == 'T') {
    int slow = -1, stop = -1;
    if (sscanf(message.c_str(), "T%d %d", &slow, &stop) == 2 && slow >= 20 && stop > slow && stop <= 3000) {
      sagSlowMv = (float)slow;
      sagStopMv = (float)stop;
      Serial.printf("Servo guard thresholds: slow at %d mV, stop at %d mV\n", slow, stop);
    } else {
      Serial.println("Invalid threshold command. Use: T250 500");
    }
    return;
  }

  // Closed-loop turn: Y<degrees> turns on the spot by that angle (+ = left, - = right) using the gyro at 50 Hz, right on the
  // car, so there is no Bluetooth delay in the loop. Y0 cancels. It slows down towards the target and stops by itself.
  if (message.charAt(0) == 'Y') {
    float delta = 0;
    if (sscanf(message.c_str(), "Y%f", &delta) == 1 && delta > -361.0f && delta < 361.0f) {
      startTurn(delta);
    } else {
      Serial.println("Invalid turn. Use: Y90 or Y-45");
    }
    return;
  }

  // Turn speed: Q<0-100> (percent) for turning on the spot (L, R). Also applies to a turn that is running right now.
  if (message.charAt(0) == 'Q') {
    int pct = -1;
    if (sscanf(message.c_str(), "Q%d", &pct) == 1 && pct >= 0 && pct <= 100) {
      turnSpeedPct = pct;
      motors(motorState[0], motorState[1], motorState[2], motorState[3]);
      Serial.printf("Turn speed: %d%%\n", pct);
    } else {
      Serial.println("Invalid turn speed. Use: Q60");
    }
    return;
  }

  // Drive speed: P<0-100> (percent) for driving straight forward or backward (U, D). Also applies to wheels that are running right now.
  if (message.charAt(0) == 'P') {
    int pct = -1;
    if (sscanf(message.c_str(), "P%d", &pct) == 1 && pct >= 0 && pct <= 100) {
      motorSpeedPct = pct;
      motors(motorState[0], motorState[1], motorState[2], motorState[3]);
      Serial.printf("Wheel speed: %d%%\n", pct);
    } else {
      Serial.println("Invalid speed. Use: P75");
    }
    return;
  }

  // H<servo-index> <angle>: "this servo is probably at this angle now" (the dashboard remembers where it left it). A servo
  // that has not been started yet starts its signal at that angle, so the next V command glides from there at the set
  // speed instead of snapping to the target. Does nothing for a servo that is already running.
  if (message.charAt(0) == 'H') {
    int servoIndex = -1, angle = -1;
    if (sscanf(message.c_str(), "H%d %d", &servoIndex, &angle) == 2 && servoIndex >= 0 && servoIndex < NUM_SERVOS &&
        angle >= 0 && angle <= 180) {
      if (angle < SERVO_ANGLE_MIN[servoIndex]) angle = SERVO_ANGLE_MIN[servoIndex];
      if (angle > SERVO_ANGLE_MAX[servoIndex]) angle = SERVO_ANGLE_MAX[servoIndex];
      attachServo(servoIndex, angle);
    } else {
      Serial.println("Invalid hold command. Use: H1 120");
    }
    return;
  }

  // Servo command format: V<servo-index> <angle> <speed deg/sec>
  // Examples: V0 90 60, V1 120 30, V3 160 120
  if (message.charAt(0) == 'V') {
    int servoIndex = -1;
    int angle = -1;
    int speed = -1;

    int fields = sscanf(message.c_str(), "V%d %d %d", &servoIndex, &angle, &speed);
    if (fields == 2 && servoIndex >= 0 && servoIndex < NUM_SERVOS) speed = servoSpeeds[servoIndex];   // no speed given: keep the servo's speed (30 deg/s at first)
    if (fields == 2 || fields == 3) {
      if (servoIndex >= 0 && servoIndex < NUM_SERVOS &&
          angle >= 0 && angle <= 180 &&
          speed >= 1 && speed <= SERVO_SPEED_MAX) {
        if (angle < SERVO_ANGLE_MIN[servoIndex]) angle = SERVO_ANGLE_MIN[servoIndex];
        if (angle > SERVO_ANGLE_MAX[servoIndex]) angle = SERVO_ANGLE_MAX[servoIndex];
        if (servoIndex == ELBOW) elbowDesired = angle;   // updateServos() pulls the elbow into the window for the shoulder's angle
        attachServo(servoIndex, angle);   // first command for this servo: start its signal at that angle
        if (servoIndex == ELBOW && !servoAttached[ELBOW]) {   // waiting for the shoulder to start
          elbowWaitSpeed = speed;
        } else {
          targetAngles[servoIndex] = angle;
          servoSpeeds[servoIndex] = speed;
        }
        Serial.printf("Servo %d | Target: %d | Speed: %d deg/sec\n",
                      servoIndex, angle, speed);
      } else {
        Serial.println("Servo index, angle or speed out of range");
      }
    } else {
      Serial.println("Invalid servo command. Use: V0 90 60");
    }
  }
}

// Moves each servo toward its target at its set speed (degrees per second, up to SERVO_SPEED_MAX). The distance to
// move is accumulated from the elapsed time, so speeds above what one-degree-per-loop steps allow (about 200 deg/s)
// work too: the servo then moves several degrees per step.
void updateServos() {
  unsigned long now = millis();

  // The elbow's target is where it was asked to go, pulled into the window that is allowed for the shoulder's angle now
  // and for the next few degrees the shoulder is about to move through.
  if (servoAttached[ELBOW]) {
    int sNow, lo, hi;
    elbowWindowNow(sNow, lo, hi);
    targetAngles[ELBOW] = elbowDesired < lo ? lo : (elbowDesired > hi ? hi : elbowDesired);
  }

  for (int i = 0; i < NUM_SERVOS; i++) {
    if (!servoAttached[i]) continue;  // not started yet: its signal pin stays silent
    if (currentAngles[i] == targetAngles[i]) { lastServoUpdate[i] = now; servoAccum[i] = 0; continue; }

    int rail = servoRail[i];
    // The gripper overloads when it squeezes an object, and the guard then holds it still. Opening it (toward 0 degrees) lets go of
    // the load, so it is always allowed, at the speed that was asked for, even while the guard has the supply stopped or slowed.
    bool gripperOpening = (i == GRIPPER && targetAngles[i] < currentAngles[i]);
    if (railState[rail] == 2 && !gripperOpening) { lastServoUpdate[i] = now; servoAccum[i] = 0; continue; }  // overload: hold still
    float speed = servoSpeeds[i] * (gripperOpening ? 1.0f : railSpeedScale[rail]);
    if (speed < 1.0f) speed = 1.0f;

    unsigned long dtMs = now - lastServoUpdate[i];
    if (dtMs > 100) dtMs = 100;  // a long pause (e.g. the loop was busy) must not turn into a jump
    lastServoUpdate[i] = now;
    servoAccum[i] += speed * dtMs / 1000.0f;
    int steps = (int)servoAccum[i];
    if (steps >= 1) {
      servoAccum[i] -= steps;
      int remaining = abs(targetAngles[i] - currentAngles[i]);
      if (steps > remaining) steps = remaining;
      int dir = (currentAngles[i] < targetAngles[i]) ? 1 : -1;
      if (i == SHOULDER && servoAttached[ELBOW]) {
        // the shoulder only moves while the elbow is inside the window for every angle it is about to pass
        while (steps > 0) {
          int lo, hi;
          elbowWindow(currentAngles[i], currentAngles[i] + dir * steps, lo, hi);
          if (currentAngles[ELBOW] >= lo && currentAngles[ELBOW] <= hi) break;
          steps--;
        }
        if (steps == 0) {          // the elbow has to move out of the way first (it is already being pulled there)
          servoAccum[i] = 0;
          if (!shoulderHeld) { shoulderHeld = true; Serial.println("Shoulder waits: the elbow has to move out of the way first"); }
          continue;
        }
        shoulderHeld = false;
      }
      currentAngles[i] += dir * steps;
      servoLastDir[i] = dir;
      writeServo(i, currentAngles[i]);
    }
  }
}

// Returns distance in cm, or -1 if no echo was received (out of range).
float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  if (duration == 0) return -1;
  return duration * 0.0343f / 2.0f;
}

// Reads the sensor periodically, prints it and notifies the BLE client.
void updateDistance() {
  unsigned long now = millis();
  if (now - lastDistanceRead < DISTANCE_INTERVAL_MS) return;
  if (turnActive) return;            // the sensor read can block for up to 25 ms: keep the turn loop fast
  lastDistanceRead = now;

  float raw = readDistanceCm();
  if (raw >= 0 && raw < SENSOR_MIN_CM) raw = -1;            // below the sensor's minimum range: noise, not an obstacle

  // Median of the last three readings (no echo counts as a very large distance), so one stray value is ignored.
  static float recent[3] = {9999.0f, 9999.0f, 9999.0f};
  static int recentAt = 0;
  recent[recentAt] = raw < 0 ? 9999.0f : raw;
  recentAt = (recentAt + 1) % 3;
  float lo = recent[0] < recent[1] ? recent[0] : recent[1];
  float hi = recent[0] < recent[1] ? recent[1] : recent[0];
  float median = recent[2] < lo ? lo : (recent[2] > hi ? hi : recent[2]);
  float cm = median >= 9999.0f ? -1.0f : median;

  // Alarm: on after BUZZER_CONFIRM close readings in a row, off above BUZZER_OFF_CM, off when nothing is in range (-1).
  static int closeReadings = 0;
  if (cm < 0) { distanceAlarm = false; closeReadings = 0; }
  else if (cm < BUZZER_ON_CM) { if (++closeReadings >= BUZZER_CONFIRM) distanceAlarm = true; }
  else { closeReadings = 0; if (cm > BUZZER_OFF_CM) distanceAlarm = false; }

  char buf[16];
  if (cm < 0) snprintf(buf, sizeof(buf), "-1");
  else snprintf(buf, sizeof(buf), "%.1f", cm);

  Serial.printf("Distance: %s cm\n", buf);

  if (deviceConnected && pDistanceCharacteristic) {
    pDistanceCharacteristic->setValue((uint8_t*)buf, strlen(buf));
    pDistanceCharacteristic->notify();
  }
}

// Frees an I2C bus whose data line a slave holds low (a sensor that was reset or lost power in the middle of a byte keeps
// driving SDA until it sees enough clock pulses): up to 9 clock pulses on SCL, then a STOP. Returns true if SDA is high after.
bool tofClearBus() {
  pinMode(TOF_SCL_PIN, OUTPUT_OPEN_DRAIN);
  pinMode(TOF_SDA_PIN, OUTPUT_OPEN_DRAIN);
  digitalWrite(TOF_SDA_PIN, HIGH);
  digitalWrite(TOF_SCL_PIN, HIGH);
  delayMicroseconds(10);
  for (int i = 0; i < 9 && digitalRead(TOF_SDA_PIN) == LOW; i++) {
    digitalWrite(TOF_SCL_PIN, LOW);  delayMicroseconds(10);
    digitalWrite(TOF_SCL_PIN, HIGH); delayMicroseconds(10);
  }
  digitalWrite(TOF_SDA_PIN, LOW);  delayMicroseconds(10);       // STOP: SDA rises while SCL is high
  digitalWrite(TOF_SDA_PIN, HIGH); delayMicroseconds(10);
  pinMode(TOF_SDA_PIN, INPUT_PULLUP);
  pinMode(TOF_SCL_PIN, INPUT_PULLUP);
  delayMicroseconds(10);
  return digitalRead(TOF_SDA_PIN) == HIGH;
}

void tofBeginBus() {
  Wire1.begin(TOF_SDA_PIN, TOF_SCL_PIN);
  Wire1.setClock(100000);       // 100 kHz: slower than the MPU's 400 kHz on purpose, the wires run along the moving arm
  Wire1.setTimeOut(5);          // ms a transfer may take (the default 50 ms makes an empty bus very slow)
}

// Why the sensor did not answer the last time it was asked (said with "not found").
const char* tofWhy = "check SDA/SCL/power";

// Is something answering at the sensor's address? A data line left held low is freed first. Quiet: it runs several times a
// second while the sensor is missing.
bool tofAnswers() {
  Wire1.end();
  pinMode(TOF_SDA_PIN, INPUT_PULLUP);
  pinMode(TOF_SCL_PIN, INPUT_PULLUP);
  delay(2);
  if (digitalRead(TOF_SCL_PIN) == LOW) { tofWhy = "SCL is held low: short to GND, or no power on the sensor board?"; return false; }
  if (digitalRead(TOF_SDA_PIN) == LOW && !tofClearBus()) {
    tofWhy = "SDA stays low: short to GND, or the sensor is stuck, power-cycle it";
    return false;
  }
  tofWhy = "check SDA/SCL/power";
  tofBeginBus();
  Wire1.beginTransmission(0x29);
  return Wire1.endTransmission() == 0;
}

// Starts the gripper's VL53L0X on Wire1 and says on the serial port why it failed. A missing sensor just means tofOk stays false
// and updateTof() tries again. A data line held low is first freed with clock pulses (that stayed "not found" for good before,
// until the whole board was restarted).
// It must never hold up loop() for long: the stop taper, soft start, straight assist and encoder drives all run there. The I2C
// driver waits 50 ms per address that does not answer, so a scan of all 126 addresses froze the car for 6 s at a time (it kept
// driving after the key was released). The wait is cut to 5 ms, and only the start-up call (scan = true) lists the devices.
bool tofInit(bool scan) {
  Wire1.end();
  pinMode(TOF_SDA_PIN, INPUT_PULLUP);
  pinMode(TOF_SCL_PIN, INPUT_PULLUP);
  delay(2);
  if (digitalRead(TOF_SCL_PIN) == LOW) { Serial.println("VL53L0X: SCL is held low (short to GND, or no power on the sensor board?)"); return false; }
  if (digitalRead(TOF_SDA_PIN) == LOW) {
    bool freed = tofClearBus();
    Serial.println(freed ? "VL53L0X: SDA was held low, freed it with clock pulses"
                         : "VL53L0X: SDA is held low and stays low (short to GND, or the sensor is stuck: power-cycle it)");
    if (!freed) return false;
  }
  tofBeginBus();
  tof.setBus(&Wire1);
  tof.setTimeout(100);
  Wire1.beginTransmission(0x29);
  if (Wire1.endTransmission() != 0) {
    if (!scan) return false;
    Serial.print("VL53L0X: nothing answers at 0x29. I2C devices on that bus:");
    int found = 0;
    for (uint8_t a = 1; a < 127; a++) {
      Wire1.beginTransmission(a);
      if (Wire1.endTransmission() == 0) { Serial.printf(" 0x%02X", a); found++; }
    }
    Serial.println(found ? "" : " none (check SDA/SCL/power)");
    return false;
  }
  // Soft reset (the chip's own reset register), the way ST's driver does it: a sensor that froze keeps its frozen state through
  // a plain re-init. The model id register reads 0 while the chip is in reset and 0xEE once it has started again.
  tof.writeReg(0xBF, 0x00);
  for (int i = 0; i < 10 && tof.readReg(0xC0) != 0x00; i++) delay(2);
  delay(2);
  tof.writeReg(0xBF, 0x01);
  for (int i = 0; i < 10 && tof.readReg(0xC0) == 0x00; i++) delay(2);
  delay(2);
  if (!tof.init()) { Serial.println("VL53L0X: it answers but its start-up (init) failed"); return false; }
  // The library does not check that what it wrote arrived, so a few settings are read back (a plug that makes poor contact).
  if (!tofSettingsArrived(tof.readReg(0x01), tof.readReg(0x0A), tof.getSignalRateLimit())) {
    Serial.println("VL53L0X: its settings did not all arrive (loose plug?), it will be started again");
    return false;
  }
  tof.startContinuous(50);
  lastTofGood = millis();
  tofBlind.started(lastTofGood);
  return true;
}

// No servo is on its way to a new angle.
bool armStill() {
  for (int i = 0; i < NUM_SERVOS; i++)
    if (servoAttached[i] && currentAngles[i] != targetAngles[i]) return false;
  return true;
}

// Reads the gripper sensor about every TOF_INTERVAL_MS and notifies the BLE client: millimetres as text, "-1" = nothing in
// range, "NA" = sensor not found. While it is missing (not wired at boot, or a plug came loose) it is asked for every
// TOF_PROBE_MS and set up once it has answered steadily (see tof_recover.h), and "not found" is said every TOF_RETRY_MS. All
// of that only while the car stands still: a start-up attempt can take a few hundred ms, which must never happen while it
// drives. A sensor that shows nothing for long while neither the car nor the arm moves is started again.
const unsigned long TOF_PROBE_MS = 250;
const unsigned long TOF_RETRY_MS = 3000;
void updateTof() {
  unsigned long now = millis();
  if (turnActive) { lastTofGood = now; tofSettle.reset(); tofBlind.started(now); return; }   // keep the turn loop fast
  bool idle = !motorState[0] && !motorState[1] && !motorState[2] && !motorState[3] && driveState == 0;
  if (!tofOk) {
    if (!idle) { tofSettle.reset(); return; }
    if (now - lastTofProbe < TOF_PROBE_MS) return;
    lastTofProbe = now;
    if (tofSettle.steady(tofAnswers(), now)) {
      tofSettle.reset();
      tofOk = tofInit(false);
      if (tofOk) { Serial.println("VL53L0X ready"); return; }
    }
    if (!tofSettle.answering && now - lastTofRetry >= TOF_RETRY_MS) {
      lastTofRetry = now;
      Serial.printf("VL53L0X not found (%s)\n", tofWhy);
      if (deviceConnected && pTofCharacteristic) {
        pTofCharacteristic->setValue((uint8_t*)"NA", 2);
        pTofCharacteristic->notify();
      }
    }
    return;
  }
  if (now - lastTofRead < TOF_INTERVAL_MS) return;
  if (!(tof.readReg(0x13) & 0x07)) {                   // RESULT_INTERRUPT_STATUS: no new measurement yet (never wait for one)
    // A healthy sensor has one every 50 ms. None for TOF_STALL_MS means it froze or the bus hung (a failed read also looks like
    // "no measurement"): restart it, and tell the PC so it does not keep showing the last value.
    if (now - lastTofGood >= TOF_STALL_MS) {
      Serial.println("VL53L0X stopped answering: restarting it");
      tofOk = false;
      tofSettle.reset();
      lastTofRetry = now;
      if (deviceConnected && pTofCharacteristic) {
        pTofCharacteristic->setValue((uint8_t*)"NA", 2);
        pTofCharacteristic->notify();
      }
    }
    return;
  }
  lastTofRead = now;
  lastTofGood = now;
  uint16_t mm = tof.readRangeContinuousMillimeters();
  if (tof.timeoutOccurred()) { tofOk = false; tofSettle.reset(); lastTofRetry = now; return; }   // answered badly: restart it
  if (tofBlind.restartDue(mm <= TOF_MAX_MM, idle && armStill(), now)) {
    Serial.println("VL53L0X: nothing in view for a while, starting it again in case it started badly");
    tofOk = tofInit(false);
    if (!tofOk) { tofSettle.reset(); lastTofRetry = now - TOF_RETRY_MS; }   // if it no longer answers, say so at once
    return;
  }
  char buf[12];
  if (mm > TOF_MAX_MM) snprintf(buf, sizeof(buf), "-1");   // the library returns 65535 on a timeout and ~8190 for "nothing"
  else snprintf(buf, sizeof(buf), "%u", (unsigned)mm);
  Serial.printf("Gripper sensor: %s mm\n", buf);
  if (deviceConnected && pTofCharacteristic) {
    pTofCharacteristic->setValue((uint8_t*)buf, strlen(buf));
    pTofCharacteristic->notify();
  }
}

// Beeps (non-blocking) while distanceAlarm is set, silent otherwise.
void updateBuzzer() {
  static unsigned long lastToggle = 0;
  static bool on = false;
  if (!distanceAlarm) {
    if (on) { on = false; digitalWrite(BUZZER_PIN, LOW); }
    return;
  }
  unsigned long now = millis();
  if (now - lastToggle >= BUZZER_BEEP_MS) {  // alternate beep / silence
    on = !on;
    digitalWrite(BUZZER_PIN, on ? HIGH : LOW);
    lastToggle = now;
  }
}

// Stores the zero point a still window shows.
void takeGyroZero(const GyroStill& window) {
  gyroBiasX = window.mean[0];
  gyroBiasY = window.mean[1];
  gyroBiasZ = window.mean[2];
}

// Averages the gyro while the car is still to find its zero offset. Takes ~1 s. If the readings show that the car moved,
// nothing is taken: updateMpu() calibrates as soon as the car stands still.
void calibrateGyro() {
  GyroStill window;
  for (int i = 0; i < MPU_CAL_SAMPLES; i++) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);  // ACCEL_XOUT_H: accelerometer, temperature, gyro
    if (Wire.endTransmission(false) == 0 && Wire.requestFrom(MPU_ADDR, (uint8_t)14) == 14) {
      int16_t raw[7];
      for (int k = 0; k < 7; k++) {
        uint8_t hi = Wire.read();
        uint8_t lo = Wire.read();
        raw[k] = (int16_t)((hi << 8) | lo);
      }
      window.add(raw[4] / MPU_GYRO_LSB_PER_DPS, raw[5] / MPU_GYRO_LSB_PER_DPS, raw[6] / MPU_GYRO_LSB_PER_DPS,
                 raw[0] / 16384.0f, raw[1] / 16384.0f, raw[2] / 16384.0f);
    }
    delay(5);
  }
  gyroZeroKnown = window.still(MPU_CAL_SAMPLES / 2);
  mpuYaw = 0;
  stillWatch.reset();
  if (gyroZeroKnown) {
    takeGyroZero(window);
    Serial.printf("Gyro bias: %.2f %.2f %.2f deg/s\n", gyroBiasX, gyroBiasY, gyroBiasZ);
  } else {
    Serial.println("Gyro calibration refused: the car moved. It calibrates by itself once the car stands still.");
  }
}

bool mpuInit() {
  // If SDA or SCL is held low (short to GND, unpowered module, missing ground) the I2C driver
  // can crash the whole board. Check the lines first and skip the MPU instead of crashing.
  Wire.end();
  pinMode(MPU_SDA_PIN, INPUT_PULLUP);
  pinMode(MPU_SCL_PIN, INPUT_PULLUP);
  delay(2);
  if (digitalRead(MPU_SDA_PIN) == LOW || digitalRead(MPU_SCL_PIN) == LOW) return false;
  Wire.begin(MPU_SDA_PIN, MPU_SCL_PIN);
  Wire.setClock(400000);

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x75);  // WHO_AM_I
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)1) != 1) return false;
  uint8_t who = Wire.read();
  Serial.printf("MPU WHO_AM_I = 0x%02X\n", who);

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);  // PWR_MGMT_1: wake up, use X-gyro clock
  Wire.write(0x01);
  if (Wire.endTransmission() != 0) return false;

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1A);  // CONFIG: digital low-pass filter ~44 Hz (less noise)
  Wire.write(0x03);
  Wire.endTransmission();

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x1B);  // GYRO_CONFIG: +-500 deg/s so fast hand turns don't clip
  Wire.write(0x08);
  Wire.endTransmission();
  // Accel stays at default +-2g (16384 LSB/g).

  delay(100);
  calibrateGyro();
  return true;
}

// Reads the MPU and updates the tilt angles (complementary filter).
void updateMpu() {
  unsigned long now = millis();
  if (mpuOk && mpuCalRequested) {
    mpuCalRequested = false;
    calibrateGyro();
    lastMpuMicros = micros();
  }
  if (mpuYawResetRequested) {
    mpuYawResetRequested = false;
    mpuYaw = 0;
  }
  if (!mpuOk) {
    // Not found yet: retry every 2 s (e.g. wired after boot) and list I2C devices.
    if (now - lastMpuRetry >= 2000) {
      lastMpuRetry = now;
      mpuOk = mpuInit();
      lastMpuMicros = micros();
      if (mpuOk) {
        Serial.println("MPU-6050 ready");
      } else {
        if (digitalRead(MPU_SDA_PIN) == LOW || digitalRead(MPU_SCL_PIN) == LOW) {
          Serial.println("MPU not found: SDA/SCL held LOW (short to GND, no power or no ground on the MPU?)");
        } else {
          Serial.print("MPU not found. I2C devices:");
          int found = 0;
          Wire.begin(MPU_SDA_PIN, MPU_SCL_PIN);
          for (uint8_t a = 1; a < 127; a++) {
            Wire.beginTransmission(a);
            if (Wire.endTransmission() == 0) { Serial.printf(" 0x%02X", a); found++; }
          }
          Wire.end();
          Serial.println(found ? "" : " none");
        }
      }
    }
    return;
  }
  if (now - lastMpuRead >= MPU_READ_INTERVAL_MS) {
    lastMpuRead = now;

    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);  // ACCEL_XOUT_H
    if (Wire.endTransmission(false) == 0 && Wire.requestFrom(MPU_ADDR, (uint8_t)14) == 14) {
      int16_t raw[7];
      for (int i = 0; i < 7; i++) {
        uint8_t hi = Wire.read();
        uint8_t lo = Wire.read();
        raw[i] = (int16_t)((hi << 8) | lo);
      }
      mpuAx = raw[0] / 16384.0f;
      mpuAy = raw[1] / 16384.0f;
      mpuAz = raw[2] / 16384.0f;
      mpuGx = raw[4] / MPU_GYRO_LSB_PER_DPS - gyroBiasX;
      mpuGy = raw[5] / MPU_GYRO_LSB_PER_DPS - gyroBiasY;
      mpuGz = raw[6] / MPU_GYRO_LSB_PER_DPS - gyroBiasZ;

      unsigned long us = micros();
      float dt = (us - lastMpuMicros) / 1e6f;
      lastMpuMicros = us;
      if (dt <= 0 || dt > 0.5f) dt = MPU_READ_INTERVAL_MS / 1000.0f;

      // Is the car certainly still? Then the gyro is only showing its own zero-point error.
      static long lastTicksL = 0, lastTicksR = 0;
      static unsigned long stillSince = 0;
      long ticksL = encoderLeftTicks, ticksR = encoderRightTicks;
      bool wheelsMoved = ticksL != lastTicksL || ticksR != lastTicksR;
      lastTicksL = ticksL;
      lastTicksR = ticksR;
      bool driving = motorState[0] || motorState[1] || motorState[2] || motorState[3] || turnActive;
      if (driving || wheelsMoved) {
        stillWatch.reset();
      } else {
        stillWatch.add(raw[4] / MPU_GYRO_LSB_PER_DPS, raw[5] / MPU_GYRO_LSB_PER_DPS, raw[6] / MPU_GYRO_LSB_PER_DPS,
                       mpuAx, mpuAy, mpuAz);
        if (stillWatch.n >= MPU_STILL_WINDOW) {
          const float zero[3] = {gyroBiasX, gyroBiasY, gyroBiasZ};
          if (stillWatch.still(MPU_STILL_WINDOW) && gyroZeroIsWrong(stillWatch, zero, gyroZeroKnown)) {
            takeGyroZero(stillWatch);
            if (!gyroZeroKnown) mpuYaw = 0;       // the heading counted without a zero point means nothing
            gyroZeroKnown = true;
            Serial.printf("Gyro zero set while standing still: %.2f %.2f %.2f deg/s\n", gyroBiasX, gyroBiasY, gyroBiasZ);
          }
          stillWatch.reset();
        }
      }
      if (driving || wheelsMoved || fabsf(mpuGz) > MPU_STILL_DPS) stillSince = 0;
      else if (stillSince == 0) stillSince = now;
      bool still = stillSince != 0 && now - stillSince >= MPU_STILL_MS;
      if (still) gyroBiasZ += MPU_STILL_BIAS_ALPHA * mpuGz;       // re-learn the zero point

      float accRoll = atan2f(mpuAy, mpuAz) * 180.0f / M_PI;
      float accPitch = atan2f(-mpuAx, sqrtf(mpuAy * mpuAy + mpuAz * mpuAz)) * 180.0f / M_PI;
      if (fabsf(mpuGz) > (still ? MPU_STILL_FREEZE_DPS : MPU_YAW_DEADBAND_DPS)) {
        mpuYaw += mpuGz * dt;
        if (mpuYaw > 180.0f) mpuYaw -= 360.0f;
        if (mpuYaw < -180.0f) mpuYaw += 360.0f;
      }
      mpuRoll = MPU_FILTER_ALPHA * (mpuRoll + mpuGx * dt) + (1 - MPU_FILTER_ALPHA) * accRoll;
      mpuPitch = MPU_FILTER_ALPHA * (mpuPitch + mpuGy * dt) + (1 - MPU_FILTER_ALPHA) * accPitch;
    }
  }
}

// ---- Closed-loop turn on the gyro ------------------------------------------------------------------------------
// Turning from the dashboard over Bluetooth overshot by 8-10 degrees on every correction (the car keeps turning for about
// a quarter of a second after the stop command arrives, so each correction pulse was bigger than the error). Here the loop
// runs on the car itself: full turn speed far away, slower and slower close to the target, power off when the predicted
// stopping point (heading + rate * TURN_COAST_S) is inside the tolerance, and short pulses to finish.
const float TURN_TOL_DEG = 1.5f;          // done when the heading is this close and the car has stopped
const float TURN_GIVE_UP_DEG = 4.0f;      // after two changes of direction it stops hunting and accepts this much
const float TURN_SETTLE_DPS = 12.0f;      // ... and is turning slower than this
const float TURN_COAST_S = 0.06f;         // how long the car still turns after the motors are switched off
const float TURN_RAMP_DEG = 40.0f;        // slow down over the last this many degrees
const unsigned long TURN_TIMEOUT_MS = 12000;
const unsigned long TURN_THERE_MS = 400;  // this long within the tolerance is done, whatever the rate reads
const int TURN_FLOOR_MOST_PCT = 75;       // the lowest power is never raised past this: more only makes the car jump
int turnFloorPct = 45;                    // lowest power that really turns the car; raised if the wheels only hum, then kept
float turnTarget = 0;                     // yaw to reach (the gyro's own frame)
unsigned long turnStartMs = 0, turnSettledSince = 0, turnPushSince = 0, turnLastSample = 0;
int turnLastDir = 0, turnReversals = 0;      // direction last driven (+1 left, -1 right) and how often it changed

float wrapDeg(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

void startTurn(float delta) {
  if (driveState == 1 || driveState == 2) endDrive(0);     // a turn takes over from a drive by encoder distance
  if (delta == 0 || !mpuOk) {
    if (turnActive) { motors(0, 0, 0, 0); }
    turnActive = false;
    turnPctNow = -1;
    if (!mpuOk && delta != 0) Serial.println("Turn needs the MPU (not found)");
    return;
  }
  turnTarget = wrapDeg(mpuYaw + delta);
  turnActive = true;
  turnStartMs = millis();
  turnSettledSince = 0;
  turnPushSince = 0;
  turnLastSample = 0;
  turnLastDir = 0;
  turnReversals = 0;
  Serial.printf("Turn by %.1f deg (target %.1f)\n", delta, turnTarget);
}

void stopTurn(const char* why, float err) {
  motors(0, 0, 0, 0);
  turnActive = false;
  turnPctNow = -1;
  Serial.printf("Turn %s: error %.1f deg\n", why, err);
}

void updateTurn() {
  if (!turnActive) return;
  unsigned long now = millis();
  if (lastMpuRead == turnLastSample) return;    // act once per new gyro sample
  turnLastSample = lastMpuRead;

  float err = wrapDeg(turnTarget - mpuYaw);     // + = still to turn left
  float rate = mpuGz;                           // deg/s, + = turning left
  float tolerance = turnReversals >= 2 ? TURN_GIVE_UP_DEG : TURN_TOL_DEG;   // no endless swinging: after two reversals it is good enough
  // Close enough: the motors go off and stay off while the heading stays there. The gyro's rate is not asked to be quiet
  // first for long: a shaking car reads fast turning although it faces the same way, and correcting that only shakes it more.
  if (fabsf(err) <= tolerance) {
    motors(0, 0, 0, 0);
    turnPushSince = 0;
    if (turnSettledSince == 0) turnSettledSince = now;
    unsigned long there = now - turnSettledSince;
    if ((there >= 100 && fabsf(rate) < TURN_SETTLE_DPS) || there >= TURN_THERE_MS) stopTurn("done", err);
    return;
  }
  turnSettledSince = 0;
  if (now - turnStartMs > TURN_TIMEOUT_MS) { stopTurn("timed out", err); return; }

  float predicted = err - rate * TURN_COAST_S;  // where the car would stop if the motors went off now
  if (fabsf(predicted) <= TURN_TOL_DEG) {       // close enough: coast in
    motors(0, 0, 0, 0);
    turnPushSince = 0;
    return;
  }
  float a = fabsf(err);
  int pct = a >= TURN_RAMP_DEG ? turnSpeedPct : turnFloorPct + (int)((turnSpeedPct - turnFloorPct) * a / TURN_RAMP_DEG);
  if (pct < turnFloorPct) pct = turnFloorPct;
  if (pct > 100) pct = 100;
  // wheels only humming (not turning) for a while: more power, and remember it
  if (fabsf(rate) < 4.0f) {
    if (turnPushSince == 0) turnPushSince = now;
    if (now - turnPushSince > 300 && turnFloorPct < TURN_FLOOR_MOST_PCT) {
      turnFloorPct = min(turnFloorPct + 10, TURN_FLOOR_MOST_PCT);
      turnPushSince = now;
      Serial.printf("Turn: wheels only hum, minimum power raised to %d%%\n", turnFloorPct);
    }
  } else {
    turnPushSince = 0;
  }
  int dir = predicted > 0 ? 1 : -1;
  if (turnLastDir != 0 && dir != turnLastDir) turnReversals++;
  turnLastDir = dir;
  turnPctNow = pct;
  if (predicted > 0) motors(0, 1, 1, 0);        // left, like the L command
  else motors(1, 0, 0, 1);                      // right, like the R command
}

// Sends "yaw,pitch,roll,gx,gy,gz,ax,ay,az" (deg x3, deg/s x3, g x3) over BLE.
void notifyMpu() {
  unsigned long now = millis();
  if (now - lastMpuNotify < MPU_NOTIFY_INTERVAL_MS) return;
  lastMpuNotify = now;

  char buf[96];
  if (mpuOk) {
    snprintf(buf, sizeof(buf), "%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.2f",
             mpuYaw, mpuPitch, mpuRoll, mpuGx, mpuGy, mpuGz, mpuAx, mpuAy, mpuAz);
  } else {
    snprintf(buf, sizeof(buf), "NA");
  }
  Serial.printf("MPU: %s\n", buf);

  if (deviceConnected && pMpuCharacteristic) {
    pMpuCharacteristic->setValue((uint8_t*)buf, strlen(buf));
    pMpuCharacteristic->notify();
  }
}

// Live pulse stream: every 200 ms, whatever is new is printed on the serial port (nothing is sent while nothing happens).
// All times are micros() of the car.
//   PBL,<t0>,<d1>,<d2>,...   left-wheel pulses: the time of the first one, then the gap in microseconds to each next one
//   PBR,...                  the same for the right wheel
//   PM,<t>,<left %>,<right %>   how much power each side was given (the straight assist lowers one side), 10 per second
//   PX,<left>,<right>        pulses the debounce threw away so far (only sent when it changed; noise on that wire)
// The dashboard's "Pulse chart" window reads this and draws it while the car moves.
const unsigned long PULSE_SEND_INTERVAL_MS = 200;
const unsigned long MOTOR_SAMPLE_INTERVAL_MS = 100;
const int MOTOR_SAMPLE_MAX = 8;
uint32_t pulseSentL = 0, pulseSentR = 0;
uint32_t motorSampleTime[MOTOR_SAMPLE_MAX];
uint8_t motorSampleScaleL[MOTOR_SAMPLE_MAX], motorSampleScaleR[MOTOR_SAMPLE_MAX];
int motorSampleCount = 0;

// Appends "<tag>,<first time>,<gap>,<gap>..." for the pulses not sent yet; returns the new length of buf.
int appendPulses(char* buf, int n, int cap, const char* tag, const uint32_t* times, uint32_t& sent, uint32_t written) {
  if (written - sent > (uint32_t)PULSE_LOG_SIZE) sent = written - PULSE_LOG_SIZE;   // the loop stalled: the oldest were overwritten
  if (written == sent) return n;
  uint32_t prev = times[sent % PULSE_LOG_SIZE];
  n += snprintf(buf + n, cap - n, "%s,%lu", tag, (unsigned long)prev);
  for (sent++; sent != written && n < cap - 20; sent++) {          // whatever does not fit goes out with the next batch
    uint32_t t = times[sent % PULSE_LOG_SIZE];
    n += snprintf(buf + n, cap - n, ",%lu", (unsigned long)(t - prev));
    prev = t;
  }
  n += snprintf(buf + n, cap - n, "\n");
  return n;
}

void updatePulseLog() {
  static unsigned long lastSend = 0, lastSample = 0;
  static unsigned long sentRejL = 0, sentRejR = 0;
  unsigned long nowMs = millis();
  bool anyMotor = motorState[0] || motorState[1] || motorState[2] || motorState[3];
  if (anyMotor && nowMs - lastSample >= MOTOR_SAMPLE_INTERVAL_MS && motorSampleCount < MOTOR_SAMPLE_MAX) {
    lastSample = nowMs;
    int i = motorSampleCount++;
    motorSampleTime[i] = micros();
    motorSampleScaleL[i] = (uint8_t)(leftScale * 100.0f + 0.5f);
    motorSampleScaleR[i] = (uint8_t)(rightScale * 100.0f + 0.5f);
  }
  if (nowMs - lastSend < PULSE_SEND_INTERVAL_MS) return;
  lastSend = nowMs;

  static char buf[1200];
  int n = 0;
  noInterrupts();
  uint32_t writtenL = pulseWriteL, writtenR = pulseWriteR;
  unsigned long rejL = encoderLeftRejected, rejR = encoderRightRejected;
  interrupts();
  n = appendPulses(buf, n, sizeof(buf), "PBL", pulseTimeL, pulseSentL, writtenL);
  n = appendPulses(buf, n, sizeof(buf), "PBR", pulseTimeR, pulseSentR, writtenR);
  for (int i = 0; i < motorSampleCount && n < (int)sizeof(buf) - 40; i++)
    n += snprintf(buf + n, sizeof(buf) - n, "PM,%lu,%d,%d\n", (unsigned long)motorSampleTime[i], (int)motorSampleScaleL[i], (int)motorSampleScaleR[i]);
  motorSampleCount = 0;
  if (rejL != sentRejL || rejR != sentRejR) {
    sentRejL = rejL;
    sentRejR = rejR;
    n += snprintf(buf + n, sizeof(buf) - n, "PX,%lu,%lu\n", rejL, rejR);
  }
  if (n > 0) Serial.write((const uint8_t*)buf, n);
}

// Sends "leftTicks,rightTicks,leftCm,rightCm,leftCmPerS,rightCmPerS" over BLE (+ = forward).
void updateEncoders() {
  unsigned long now = millis();
  unsigned long dt = now - lastEncoderNotify;
  if (dt < ENCODER_NOTIFY_INTERVAL_MS) return;
  lastEncoderNotify = now;

  noInterrupts();
  long left = encoderLeftTicks;
  long right = encoderRightTicks;
  interrupts();

  float seconds = dt / 1000.0f;
  float leftSpeed = (left - lastEncoderLeftTicks) * ENCODER_CM_PER_TICK / seconds;
  float rightSpeed = (right - lastEncoderRightTicks) * ENCODER_CM_PER_TICK / seconds;
  lastEncoderLeftTicks = left;
  lastEncoderRightTicks = right;

  char buf[96];
  snprintf(buf, sizeof(buf), "%ld,%ld,%.1f,%.1f,%.1f,%.1f,%d",
           left, right, left * ENCODER_CM_PER_TICK, right * ENCODER_CM_PER_TICK, leftSpeed, rightSpeed, driveState);
  Serial.printf("Encoder: %s\n", buf);

  if (deviceConnected && pEncoderCharacteristic) {
    pEncoderCharacteristic->setValue((uint8_t*)buf, strlen(buf));
    pEncoderCharacteristic->notify();
  }
}

// ---- Servo overload guard -----------------------------------------------------------------------------------
// Watches each servo supply and reacts to a voltage sag: at sagSlowMv the servos on that supply move at half
// speed, at sagStopMv they stop where they are (targets are set to the current angles) until the voltage recovers.
void updateServoGuard() {
  static unsigned long last = 0;
  unsigned long now = millis();
  if (now - last < 20) return;
  last = now;
  for (int r = 0; r < 2; r++) {
    uint32_t samples[9];                                    // median of 9 readings: a noise spike cannot move it
    for (int k = 0; k < 9; k++) samples[k] = analogReadMilliVolts(RAIL_PINS[r]);
    for (int a = 1; a < 9; a++) {                           // insertion sort
      uint32_t key = samples[a];
      int b = a - 1;
      while (b >= 0 && samples[b] > key) { samples[b + 1] = samples[b]; b--; }
      samples[b + 1] = key;
    }
    float pinMv = (float)samples[4];
    float spread = (float)(samples[8] - samples[0]) * RAIL_DIVIDER;   // how noisy the pin is right now, expressed at the rail
    if (spread > railNoise[r]) railNoise[r] = spread;
    railPresent[r] = (pinMv > 800.0f && pinMv < 3150.0f);  // something sensible is wired to this pin
    if (!railPresent[r]) {
      railState[r] = 0; railSpeedScale[r] = 1.0f; railBase[r] = 0; railV[r] = 0; railSagSince[r] = 0;
      continue;
    }
    float v = pinMv * RAIL_DIVIDER;                                         // rail voltage in mV
    railV[r] = (railV[r] == 0) ? v : railV[r] + 0.25f * (v - railV[r]);     // light smoothing
    if (railBase[r] == 0) railBase[r] = railV[r];
    // The normal level follows the voltage slowly in both directions (battery drift), and is frozen while the guard is
    // slowing or stopping the servos. A short rise (a servo pushes energy back into the supply) can therefore not
    // raise it and later look like a sag.
    if (railState[r] == 0 && (railBase[r] - railV[r]) < sagSlowMv) railBase[r] += 0.002f * (railV[r] - railBase[r]);
    float sag = railBase[r] - railV[r];                                      // negative = above the normal level
    if (sag > railSagMax[r]) railSagMax[r] = sag;

    if (!servoGuardOn) {      // guard switched off from the dashboard: only report, never slow or stop
      railState[r] = 0; railSpeedScale[r] = 1.0f; railSagSince[r] = 0; railStopSince[r] = 0;
      continue;
    }
    if (railState[r] == 2) {  // stopped: resume once the voltage is back and the hold time has passed
      if (sag < sagSlowMv && now - railStoppedAt[r] >= SAG_HOLD_MS) { railState[r] = 0; railSpeedScale[r] = 1.0f; }
      continue;
    }
    if (sag >= sagStopMv) {   // a real overload has to last 100 ms, so a single noisy reading cannot stop the servos
      if (railStopSince[r] == 0) railStopSince[r] = now;
    } else {
      railStopSince[r] = 0;
    }
    if (railStopSince[r] != 0 && now - railStopSince[r] >= 100) {
      railState[r] = 2;
      railStoppedAt[r] = now;
      railSpeedScale[r] = 0.0f;
      for (int i = 0; i < NUM_SERVOS; i++) {
        if (servoRail[i] != r) continue;
        int hold = currentAngles[i];
        if (servoAttached[i] && servoLastDir[i] != 0) {  // step back from the load to relieve the pushing force
          hold -= servoLastDir[i] * SERVO_BACKOFF_DEG;
          if (hold < SERVO_ANGLE_MIN[i]) hold = SERVO_ANGLE_MIN[i];
          if (hold > SERVO_ANGLE_MAX[i]) hold = SERVO_ANGLE_MAX[i];
          if (i == ELBOW) hold = clampElbowForShoulder(hold);
          currentAngles[i] = hold;
          writeServo(i, hold);
        }
        targetAngles[i] = hold;                          // and hold there until the supply has recovered
        if (i == ELBOW) elbowDesired = hold;             // (the elbow limit follows the elbow's asked-for angle)
      }
      Serial.printf("Servo overload on supply %d: sag %.0f mV, servos stopped\n", r, sag);
    } else if (sag >= sagSlowMv) {
      if (railSagSince[r] == 0) railSagSince[r] = now;
      if (now - railSagSince[r] >= 100) { railState[r] = 1; railSpeedScale[r] = 0.5f; }
    } else {
      railSagSince[r] = 0; railState[r] = 0; railSpeedScale[r] = 1.0f;
    }
  }
}

// Sends "armV,gripperV,armSagMv,gripperSagMv,armState,gripperState,...;limit message" (V = -1: no divider wired; state 0 ok, 1 slowed, 2 stopped).
void notifyServoStatus() {
  static unsigned long last = 0;
  unsigned long now = millis();
  if (now - last < 200) return;
  last = now;
  char buf[200];
  snprintf(buf, sizeof(buf), "%.2f,%.2f,%.0f,%.0f,%d,%d,%.0f,%.0f,%.2f,%.2f",
           railPresent[0] ? railV[0] / 1000.0f : -1.0f, railPresent[1] ? railV[1] / 1000.0f : -1.0f,
           railPresent[0] ? railSagMax[0] : 0.0f, railPresent[1] ? railSagMax[1] : 0.0f,
           railState[0], railState[1], railNoise[0], railNoise[1],
           railPresent[0] ? railBase[0] / 1000.0f : -1.0f, railPresent[1] ? railBase[1] / 1000.0f : -1.0f);
  size_t at = strlen(buf);                                   // the angle the elbow limit is holding the elbow at (-1 = no limit acting)
  snprintf(buf + at, sizeof(buf) - at, ",%d", elbowHeldAngle());
  char msg[110];
  elbowLimitMessage(msg, sizeof(msg));                      // a limit message (or nothing) goes after the ';'
  size_t used = strlen(buf);
  snprintf(buf + used, sizeof(buf) - used, ";%s", msg);
  railNoise[0] = railNoise[1] = 0;  // start a fresh window
  railSagMax[0] = railSagMax[1] = 0;
  if (deviceConnected && pServoStatusCharacteristic) {
    pServoStatusCharacteristic->setValue((uint8_t*)buf, strlen(buf));
    pServoStatusCharacteristic->notify();
  }
}

// ---- Straight-drive assist --------------------------------------------------------------------------------
// While the car drives straight forward or backward, a PI controller lowers the power of the side that is ahead so
// the heading stays where it was when the drive started. The heading error comes from the GYRO when the MPU is
// working (it does not depend on the encoders being right or on which wire is on which pin), otherwise from the
// difference in encoder ticks between the two sides. What it learns about the motor imbalance is kept for the next
// drive in the same direction. Tuned in a simulation with wheels that differ by 10-25%.
const float STRAIGHT_DEG_PER_TICK = 1.95f;        // heading change caused by 1 tick of left-right difference (about 15 cm track)
const float STRAIGHT_KP = 0.04f;                  // power trim per tick of left-right difference
const float STRAIGHT_KI = 0.05f;                  // power trim per (tick * second)
const float STRAIGHT_TRIM_MAX = 0.35f;            // never reduce one side by more than 35%
const unsigned long STRAIGHT_PERIOD_MS = 50;      // control rate (20 Hz)
const unsigned long STRAIGHT_SETTLE_MS = 250;     // let the car start moving before correcting
bool straightActive = false;
int straightDir = 0;
float straightTrimI = 0, straightTrimFwd = 0, straightTrimRev = 0;
long straightStartL = 0, straightStartR = 0;
float straightStartYaw = 0;
unsigned long straightStartMs = 0, lastStraightMs = 0;

// trim > 0: left side is ahead, reduce it. trim < 0: right side is ahead, reduce it.
void setStraightScales(float trim) {
  float newLeft = trim > 0 ? 1.0f - trim : 1.0f;
  float newRight = trim < 0 ? 1.0f + trim : 1.0f;
  if (newLeft == leftScale && newRight == rightScale) return;
  leftScale = newLeft;
  rightScale = newRight;
  motors(motorState[0], motorState[1], motorState[2], motorState[3]);  // apply to wheels that are running now
}

void updateStraightAssist() {
  unsigned long now = millis();
  if (now - lastStraightMs < STRAIGHT_PERIOD_MS) return;
  float dt = (now - lastStraightMs) / 1000.0f;
  lastStraightMs = now;

  int dir = 0;  // +1 straight forward, -1 straight backward, 0 = stopped or turning
  if (motorState[0] && motorState[2] && !motorState[1] && !motorState[3]) dir = 1;
  else if (motorState[1] && motorState[3] && !motorState[0] && !motorState[2]) dir = -1;

  if (straightMode == 0 || dir == 0) {
    if (straightActive) {  // drive ended: remember what was learned
      if (straightDir > 0) straightTrimFwd = straightTrimI; else straightTrimRev = straightTrimI;
      straightActive = false;
    }
    setStraightScales(0.0f);  // both sides at full power again
    return;
  }

  if (!straightActive || straightDir != dir) {  // a new straight drive starts
    if (straightActive) {
      if (straightDir > 0) straightTrimFwd = straightTrimI; else straightTrimRev = straightTrimI;
    }
    straightActive = true;
    straightDir = dir;
    noInterrupts();
    straightStartL = encoderLeftTicks;
    straightStartR = encoderRightTicks;
    interrupts();
    straightStartMs = now;
    straightStartYaw = mpuYaw;
    straightTrimI = (dir > 0) ? straightTrimFwd : straightTrimRev;  // start with what was learned before
    setStraightScales(straightTrimI);
    return;
  }

  if (now - straightStartMs < STRAIGHT_SETTLE_MS) return;

  // Heading error in "ticks of left-right difference": + = the left side is ahead (the car turned right).
  bool wantGyro = (straightMode & 1) && mpuOk;
  bool wantEnc = (straightMode & 2) || ((straightMode & 1) && !mpuOk);  // encoders also back up a missing gyro
  float eGyro = 0, eEnc = 0;
  bool haveGyro = false, haveEnc = false;
  if (wantGyro) {
    float yawErr = mpuYaw - straightStartYaw;       // + = turned left (counter-clockwise), so the right side is ahead
    while (yawErr > 180.0f) yawErr -= 360.0f;
    while (yawErr < -180.0f) yawErr += 360.0f;
    // Forward: turned left = the right side is ahead. Backward it is the other way round (turned left = the LEFT side is
    // ahead), so the sign flips with the driving direction; without this the correction made a reverse drive veer more.
    eGyro = -yawErr / STRAIGHT_DEG_PER_TICK * straightDir;
    haveGyro = true;
  }
  if (wantEnc) {
    noInterrupts();
    long l = encoderLeftTicks;
    long r = encoderRightTicks;
    interrupts();
    long dl = labs(l - straightStartL);
    long dr = labs(r - straightStartR);
    long hi = dl > dr ? dl : dr, lo = dl > dr ? dr : dl;
    bool moving = (dl + dr) >= 6;
    bool trusted = !(hi > 20 && lo * 5 < hi);       // one encoder reporting almost nothing: don't trust it
    if (moving && trusted) {
      eEnc = (float)(dl - dr);                      // + = the left side has gone farther
      haveEnc = true;
    }
  }
  float e;
  if (haveGyro && haveEnc) e = 0.5f * (eGyro + eEnc);
  else if (haveGyro) e = eGyro;
  else if (haveEnc) e = eEnc;
  else return;                                      // nothing reliable to steer by yet
  straightTrimI += STRAIGHT_KI * e * dt;
  if (straightTrimI > STRAIGHT_TRIM_MAX) straightTrimI = STRAIGHT_TRIM_MAX;
  if (straightTrimI < -STRAIGHT_TRIM_MAX) straightTrimI = -STRAIGHT_TRIM_MAX;
  float trim = STRAIGHT_KP * e + straightTrimI;
  if (trim > STRAIGHT_TRIM_MAX) trim = STRAIGHT_TRIM_MAX;
  if (trim < -STRAIGHT_TRIM_MAX) trim = -STRAIGHT_TRIM_MAX;
  setStraightScales(trim);
}

class ServerCallbacks: public BLEServerCallbacks {
  void onConnect(BLEServer* server) override {
    deviceConnected = true;
    Serial.println("BLE Client Connected");
  }

  void onDisconnect(BLEServer* server) override {
    deviceConnected = false;
    turnActive = false;
    turnPctNow = -1;
    endDrive(0);
    motors(0, 0, 0, 0);
    Serial.println("BLE Client Disconnected");
    BLEDevice::startAdvertising();
  }
};

class CharacteristicCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* characteristic) override {
    String received = characteristic->getValue();

    if (received.length() == 0) return;

    handleCommand(received);
  }
};

void setup() {
  Serial.begin(115200);

  // Status LED: show WHY the board started (power-on, brownout, RST button, crash) for a moment.
  esp_reset_reason_t why = esp_reset_reason();
  switch (why) {
    case ESP_RST_POWERON:   statusLed(40, 40, 40); break;  // white   = normal power-on
    case ESP_RST_BROWNOUT:  statusLed(60, 0, 0);   break;  // red     = supply dipped too low
    case ESP_RST_EXT:       statusLed(0, 40, 40);  break;  // cyan    = RST button / external reset
    case ESP_RST_SW:        statusLed(40, 20, 0);  break;  // orange  = software restart
    default:                statusLed(50, 0, 50);  break;  // magenta = crash / watchdog / other
  }
  delay(1200);

  // After a brownout/crash: flash YELLOW once per start-up step the previous boot had completed (see markStage),
  // so you can see where it died. One long violet flash = it died before step 1.
  if (why != ESP_RST_POWERON && why != ESP_RST_EXT && why != ESP_RST_SW) {
    uint8_t lastStep = (bootMagic == BOOT_MAGIC) ? bootStage : 0;
    Serial.printf("Previous start died after step %d\n", lastStep);
    if (lastStep == 0) {
      statusLed(40, 0, 60); delay(800); statusLed(0, 0, 0); delay(300);
    }
    for (int i = 0; i < lastStep; i++) {
      statusLed(60, 45, 0); delay(250); statusLed(0, 0, 0); delay(250);
    }
    delay(500);
  }
  markStage(0);
  statusLed(0, 0, 40);                                      // blue    = starting up

  // Wheel PWM (1 kHz, 8-bit). Uses 4 of the 8 LEDC channels; the 4 servos use the other 4.
  for (int i = 0; i < 4; i++) {
    if (!ledcAttach(MOTOR_PINS[i], MOTOR_PWM_FREQ_HZ, MOTOR_PWM_BITS)) {
      Serial.printf("ERROR: could not attach motor pin %d\n", MOTOR_PINS[i]);
    }
  }
  motors(0, 0, 0, 0);
  markStage(1);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);

  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
  markStage(2);

  // Wheel encoders: D0 pulses HIGH once per slot.
  pinMode(ENCODER_LEFT_PIN, INPUT);
  pinMode(ENCODER_RIGHT_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_PIN), encoderLeftIsr, RISING);
  attachInterrupt(digitalPinToInterrupt(ENCODER_RIGHT_PIN), encoderRightIsr, RISING);
  markStage(3);

  analogSetPinAttenuation(RAIL_PINS[0], ADC_11db);  // servo supply dividers: read up to about 3.1 V
  analogSetPinAttenuation(RAIL_PINS[1], ADC_11db);

  mpuOk = mpuInit();
  markStage(4);
  lastMpuMicros = micros();
  Serial.println(mpuOk ? "MPU-6050 ready (keep the car still while it calibrates)" : "ERROR: MPU-6050 not found (check SDA/SCL/power)");

  // (The gripper's VL53L0X is started at the end of setup(), after the radio: one load at a time on the 3V3 rail.)

  // Servo signals are not started here: each servo starts when it is first commanded (see attachServo).

  Serial.println("Letting the supply settle before the Bluetooth radio starts");
  delay(RADIO_SETTLE_MS);
  const uint32_t fullMhz = getCpuFrequencyMhz();
  setCpuFrequencyMhz(80);                         // the slowest the radio allows: less current while it starts (see RADIO_SETTLE_MS)
  BLEDevice::init("AI_Car");
  markStage(5);
  // Default BLE transmit power on purpose: a stronger radio draws bigger current bursts, and this board's 3V3 rail
  // (shared with the MPU, ultrasonic sensor and encoders) is close to its limit at power-on.
  BLEDevice::setMTU(185);  // MPU notifications are longer than the default 20 bytes

  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  // 30 attribute handles: the default 15 is exactly used up by the five characteristics before the gripper sensor's.
  BLEService* pService =
    pServer->createService(BLEUUID("12345678-1234-1234-1234-1234567890AB"), 30);

  pCharacteristic = pService->createCharacteristic(
    "87654321-4321-4321-4321-BA0987654321",
    BLECharacteristic::PROPERTY_WRITE |
    BLECharacteristic::PROPERTY_WRITE_NR
  );

  pCharacteristic->setCallbacks(new CharacteristicCallbacks());

  // Distance (cm, ASCII text, "-1" = no echo) notified to the client.
  pDistanceCharacteristic = pService->createCharacteristic(
    DISTANCE_CHAR_UUID,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_NOTIFY
  );
  pDistanceCharacteristic->addDescriptor(new BLE2902());

  // MPU-6050 data, ASCII "pitch,roll,ax,ay,az,gx,gy,gz" ("NA" = sensor not found).
  pMpuCharacteristic = pService->createCharacteristic(
    MPU_CHAR_UUID,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_NOTIFY
  );
  pMpuCharacteristic->addDescriptor(new BLE2902());

  // Wheel encoders, ASCII "leftTicks,rightTicks,leftCm,rightCm,leftCm/s,rightCm/s".
  pEncoderCharacteristic = pService->createCharacteristic(
    ENCODER_CHAR_UUID,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_NOTIFY
  );
  pEncoderCharacteristic->addDescriptor(new BLE2902());

  // Servo supply voltages and overload state, ASCII "armV,gripperV,armSagMv,gripperSagMv,armState,gripperState".
  pServoStatusCharacteristic = pService->createCharacteristic(
    SERVO_STATUS_CHAR_UUID,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_NOTIFY
  );
  pServoStatusCharacteristic->addDescriptor(new BLE2902());

  // Gripper sensor (mm, ASCII text, "-1" = nothing in range, "NA" = sensor not found) notified to the client.
  pTofCharacteristic = pService->createCharacteristic(
    TOF_CHAR_UUID,
    BLECharacteristic::PROPERTY_READ |
    BLECharacteristic::PROPERTY_NOTIFY
  );
  pTofCharacteristic->addDescriptor(new BLE2902());

  pService->start();
  markStage(6);

  BLEAdvertising* pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->addServiceUUID("12345678-1234-1234-1234-1234567890AB");
  pAdvertising->start();
  markStage(7);
  setCpuFrequencyMhz(fullMhz);                    // the radio is up: back to full speed

  tofOk = tofInit(true);
  lastTofRetry = millis();
  Serial.println(tofOk ? "VL53L0X ready" : "VL53L0X not found (it is looked for again while the car stands still)");

  Serial.println("AI_Car BLE Ready");
  Serial.println("Motor commands: U, D, L, R, S");
  Serial.println("Servo commands: V<0-3> <angle 0-180> <speed 1-600 deg/sec>, e.g. V0 90 60");
}

// Status light: steady green = a client is connected, slow green blink = advertising (waiting),
// fast red blink = nobody connected and NOT advertising (the car is invisible).
void updateStatusLed() {
  static unsigned long lastUpdate = 0;
  unsigned long now = millis();
  if (now - lastUpdate < 100) return;
  lastUpdate = now;
  if (deviceConnected) {
    statusLed(0, 40, 0);
  } else if (BLEDevice::getAdvertising()->isAdvertising()) {
    statusLed(0, (now / 500) % 2 ? 40 : 0, 0);
  } else {
    statusLed((now / 150) % 2 ? 60 : 0, 0, 0);
  }
}

// Safety net: if nobody is connected the car must be advertising, otherwise it is invisible until a reset.
void ensureAdvertising() {
  static unsigned long lastCheck = 0;
  unsigned long now = millis();
  if (now - lastCheck < 3000) return;
  lastCheck = now;
  if (!deviceConnected && !BLEDevice::getAdvertising()->isAdvertising()) {
    BLEDevice::startAdvertising();
    Serial.println("Advertising had stopped: restarted");
  }
}

void loop() {
  static bool loopMarked = false;
  if (!loopMarked) { markStage(8); loopMarked = true; }
  ensureAdvertising();
  updateStatusLed();
  updateServos();
  updateDistance();
  updateTof();
  updateBuzzer();
  updateMpu();
  updateTurn();
  notifyMpu();
  updateEncoders();
  updateDrive();
  updatePulseLog();
  updateSoftStart();
  updateStraightAssist();
  updateServoGuard();
  notifyServoStatus();
  delay(2);
}
