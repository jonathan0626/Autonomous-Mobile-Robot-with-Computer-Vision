#include "RobotDrive.h"

#include <Arduino.h>
#include <PID_v1.h>
#include <math.h>

namespace robot {
namespace {

constexpr int maxTicks = 260;  // Encoder A transitions per 100 ms at full speed.
constexpr uint8_t forwardFloor = 60;
constexpr uint8_t turnFloor = 80;
constexpr double ki = 6.5;
constexpr double kd = 0.0;

struct Wheel {
  const uint8_t enable, in1, in2, channelA, channelB;
  const bool inverted;
  volatile int32_t ticks = 0;
  double measured = 0, output = 0, target = 0;
  bool reverse = false;
  PID pid;

  Wheel(uint8_t pwm, uint8_t a, uint8_t b, uint8_t encA, uint8_t encB, bool invert)
      : enable(pwm), in1(a), in2(b), channelA(encA), channelB(encB), inverted(invert),
        pid(&measured, &output, &target, navigation.kp, ki, kd, DIRECT) {}

  void setup(Profile profile, void (*onEdge)()) {
    pinMode(enable, OUTPUT);
    analogWrite(enable, 0);
    pinMode(in1, OUTPUT);
    pinMode(in2, OUTPUT);
    pinMode(channelA, INPUT);
    pinMode(channelB, INPUT);
    attachInterrupt(digitalPinToInterrupt(channelA), onEdge, CHANGE);
    pid.SetTunings(profile.kp, ki, kd);
    pid.SetSampleTime(sampleMs);
    pid.SetOutputLimits(0, profile.maxPwm);
  }

  void onEdge() {
    // Decode both edges, even if a reversal occurs between rising edges.
    ticks += digitalRead(channelA) == digitalRead(channelB) ? -1 : 1;
  }

  void setTarget(float speed) {
    const bool reversing = speed < 0;
    if (target != 0 && (speed == 0 || reversing != reverse)) {
      // Drop enable before changing polarity. MANUAL -> AUTOMATIC seeds
      // the next PID integral from zero instead of the previous drive effort.
      analogWrite(enable, 0);
      pid.SetMode(MANUAL);
      output = 0;
    }
    reverse = reversing;
    if (speed > 1) speed = 1;
    if (speed < -1) speed = -1;
    target = fabs(speed) * maxTicks;
  }

  void regulate(int32_t count, uint32_t elapsedMs, uint8_t floorPwm) {
    if (target == 0) return;
    // The bridge controls polarity. PID regulates speed magnitude in both directions.
    measured = fabs(static_cast<double>(count)) * sampleMs / elapsedMs;
    pid.SetMode(AUTOMATIC);
    if (!pid.Compute()) return;
    const bool backwards = reverse != inverted;
    digitalWrite(in1, backwards ? HIGH : LOW);
    digitalWrite(in2, backwards ? LOW : HIGH);
    analogWrite(enable, output < floorPwm ? floorPwm : static_cast<int>(output));
  }
};

Wheel left(5, 8, 9, 2, 4, false);
Wheel right(6, 10, 11, 3, 7, false);
uint8_t reverseFloor, floorPwm;
uint32_t lastCommandMs, lastSampleMs;
bool active = false;

void leftEdge() { left.onEdge(); }
void rightEdge() { right.onEdge(); }

void stop() {
  left.setTarget(0);
  right.setTarget(0);
  active = false;
}

}  // namespace

void begin(Profile profile) {
  left.setup(profile, leftEdge);
  right.setup(profile, rightEdge);
  reverseFloor = profile.reverseFloor;
  lastSampleMs = millis();
}

void command(float linear, float angular) {
  const float l = linear - angular;
  const float r = linear + angular;
  if (!isfinite(l) || !isfinite(r) || (l == 0 && r == 0)) {
    stop();
    return;
  }
  floorPwm = forwardFloor;
  if (linear < -0.05f && fabs(angular) < 0.1f) floorPwm = reverseFloor;
  if (fabs(linear) < 0.05f && fabs(angular) >= 0.1f) floorPwm = turnFloor;

  left.setTarget(l);
  right.setTarget(r);
  lastCommandMs = millis();
  active = true;
}

void update(bool connected) {
  const uint32_t now = millis();
  if (active && (!connected || now - lastCommandMs >= commandTimeoutMs)) stop();

  // Drain both encoders while idle as well, so coast-down counts cannot accumulate.
  const uint32_t elapsed = now - lastSampleMs;
  if (elapsed < sampleMs) return;
  noInterrupts();
  const int32_t leftCount = left.ticks;
  const int32_t rightCount = right.ticks;
  left.ticks = right.ticks = 0;
  interrupts();

  if (active) {
    left.regulate(leftCount, elapsed, floorPwm);
    right.regulate(rightCount, elapsed, floorPwm);
  }
  // PID_v1 also tracks millis(). Schedule from the completed update so a
  // tick during computation doesn't make the next Compute() a millisecond early.
  lastSampleMs = millis();
}

}  // namespace robot
