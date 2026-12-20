#include <Arduino.h>
#include <RobotDrive.h>
#include "../../sketchbook/light_receive_data/BeaconSensors.h"

#ifdef NDEBUG
#undef NDEBUG  // These checks also run when the host build uses release flags.
#endif
#include <cassert>
#include <cstdio>
#include <limits>

namespace {
uint32_t clockMs;
int pins[14];
void (*encoder[2])();
bool masked;

void advance(uint32_t ms, bool connected = true) {
  clockMs += ms;
  robot::update(connected);
  assert(!masked);
}

void expectPwm(int left, int right) {
  assert(pins[5] == left && pins[6] == right);
}

void edge(int wheel, bool positive) {
  const int a = wheel == 0 ? 2 : 3;
  const int b = wheel == 0 ? 4 : 7;
  pins[a] ^= 1;
  pins[b] = positive ? !pins[a] : pins[a];
  encoder[wheel]();
}

void testPolarityAndFeedback() {
  robot::begin(robot::navigation);
  advance(100);
  expectPwm(0, 0);
  robot::command(0.5f, 0);
  advance(100);
  expectPwm(162, 162);
  assert(!pins[8] && pins[9] && !pins[10] && pins[11]);

  robot::command(-0.5f, 0);
  expectPwm(0, 0);  // Disable first, then restart with a clean integrator.
  advance(100);
  expectPwm(162, 162);
  assert(pins[8] && !pins[9] && pins[10] && !pins[11]);

  for (int i = 0; i < 130; ++i) {
    edge(0, false);
    edge(1, true);
  }
  advance(100);
  expectPwm(100, 100);  // At target speed both encoders give the same magnitude.

  robot::command(0, 0);
  expectPwm(0, 0);
  robot::command(0.5f, 0);
  for (int i = 0; i < 130; ++i) {
    edge(0, i % 2 == 0);  // Forward and backward transitions cancel.
    edge(1, true);
  }
  advance(100);
  expectPwm(162, 60);
}

void testMixingAndLimits() {
  robot::command(0, 0);
  robot::begin(robot::navigation);
  robot::command(0, 0.1f);
  advance(100);
  expectPwm(80, 80);
  assert(pins[8] && !pins[9] && !pins[10] && pins[11]);

  robot::command(1, 1);
  assert(pins[5] == 0);  // Zero target takes effect before the next sample.
  advance(100);
  expectPwm(0, 250);

  robot::command(0, 0);
  robot::begin(robot::photography);
  robot::command(-0.1f, 0);
  advance(100);
  expectPwm(90, 90);
  robot::command(0.5f, 0);
  advance(100);
  expectPwm(201, 201);
  advance(100);
  expectPwm(220, 220);
}

void testWatchdog() {
  robot::command(0, 0);
  robot::begin(robot::photography);
  robot::command(0.5f, 0);
  advance(400);
  robot::command(0.5f, 0);
  advance(100);
  expectPwm(220, 220);  // A heartbeat refreshes the deadline without resetting PID.
  robot::command(std::numeric_limits<float>::quiet_NaN(), 0);
  expectPwm(0, 0);
  robot::command(0.5f, 0);
  advance(100);
  robot::command(0, std::numeric_limits<float>::infinity());
  expectPwm(0, 0);

  robot::command(0.5f, 0);
  advance(100);
  advance(1, false);
  expectPwm(0, 0);
  advance(100);
  expectPwm(0, 0);  // Reconnection alone cannot resume motion.

  clockMs = UINT32_MAX - 200;
  advance(0);
  robot::command(0.5f, 0);
  advance(100);
  expectPwm(201, 201);
  advance(399);
  expectPwm(220, 220);
  advance(1);
  expectPwm(0, 0);  // Deadline can fall between control samples.
}

void testSensors() {
  volatile IrWindow ir;
  ir.record(UINT32_MAX - 9, true);
  ir.record(10, false);
  ir.record(30, true);
  assert(ir.finish(40) == 30);
  assert(ir.finish(90) == 50);
  ir.record(90, false);
  assert(ir.finish(140) == 0);

  LightSamples samples;
  samples.add(0);
  samples.add(1023);
  for (int i = 0; i < 8; ++i) samples.add(420);
  assert(samples.full() && samples.trimmedMean() == 420);
}
}  // namespace

uint32_t millis() { return clockMs; }
void pinMode(uint8_t, int) {}
void digitalWrite(uint8_t pin, int value) { pins[pin] = value; }
void analogWrite(uint8_t pin, int value) { pins[pin] = value; }
int digitalRead(uint8_t pin) { return pins[pin]; }
int digitalPinToInterrupt(uint8_t pin) { return pin - 2; }
void attachInterrupt(int id, void (*callback)(), int mode) {
  assert(id >= 0 && id < 2 && mode == CHANGE);
  encoder[id] = callback;
}
void noInterrupts() { assert(!masked); masked = true; }
void interrupts() { assert(masked); masked = false; }

int main() {
  testPolarityAndFeedback();
  testMixingAndLimits();
  testWatchdog();
  testSensors();
  std::puts("Firmware motor, watchdog and sensor tests passed.");
}
