#include "mobile_robot/navigation.hpp"

#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
using namespace mobile_robot::navigation;

void check(bool condition, const char* expression, int line) {
  if (!condition) {
    throw std::runtime_error("line " + std::to_string(line) + ": " + expression);
  }
}

#define CHECK(condition) check((condition), #condition, __LINE__)

bool stopped(Command cmd) {
  return cmd.linear == 0 && cmd.angular == 0;
}

struct Rig {
  explicit Rig(Config config = {}) : controller(config) {}

  void start(int profile = 600, float ratio = 0.0f) {
    controller.lightSample(600, now);
    controller.irSample(ratio, now);
    CHECK(controller.start(profile, now, {}));
  }

  Command tick(int adc = 600, float ratio = 0.0f, Switches switches = {}) {
    now += 50;
    controller.lightSample(adc, now);
    controller.irSample(ratio, now);
    return controller.step(now, switches);
  }

  Millis now = 0;
  Controller controller;
};

void startupAndDisarm() {
  Controller controller;
  CHECK(stopped(controller.step(0, {false, true})));
  CHECK(!controller.start(600, 0, {}));
  controller.lightSample(600, 0);
  CHECK(!controller.start(600, 0, {}));
  controller.irSample(0.0f, 0);
  CHECK(!controller.start(100, 0, {}));
  CHECK(!controller.start(600, 0, {true, false}));
  CHECK(!controller.start(600, 0, {false, true}));
  CHECK(controller.start(600, 0, {}));
  CHECK(!controller.start(1500, 0, {}));
  CHECK(controller.step(0, {}).linear > 0);
  controller.stop();
  CHECK(controller.state() == State::WaitStart);
  CHECK(stopped(controller.step(50, {})));
  CHECK(!controller.start(600, 50, {}));
}

void telemetryFaults() {
  Rig rig;
  rig.start();
  for (int i = 0; i < 5; ++i) CHECK(rig.tick().linear > 0);
  // Only light is refreshed while IR times out.
  for (int i = 0; i < 6; ++i) {
    rig.now += 50;
    rig.controller.lightSample(600, rig.now);
    rig.controller.step(rig.now, {});
  }
  CHECK(rig.controller.state() == State::SensorFault);
  CHECK(stopped(rig.tick()));
  CHECK(rig.controller.start(600, rig.now, {}));
  CHECK(stopped(rig.tick(-1)));
  CHECK(rig.controller.state() == State::SensorFault);

  rig.start();
  CHECK(stopped(rig.tick(1024)));
  rig.start();
  CHECK(stopped(rig.tick(500, std::numeric_limits<float>::quiet_NaN())));
  rig.start();
  CHECK(stopped(rig.tick(500, 1.01f)));
  rig.start();
  CHECK(stopped(rig.tick(500, -0.01f)));
  rig.start();
  CHECK(stopped(rig.controller.step(rig.now - 1, {})));
  CHECK(rig.controller.state() == State::SensorFault);

  rig.start();
  rig.now += 350;  // packets resume before the next control tick
  CHECK(stopped(rig.tick()));
  CHECK(rig.controller.state() == State::SensorFault);

  rig.start();
  for (int i = 0; i < 8; ++i) {
    rig.now += 50;
    rig.controller.lightSample(600, rig.now);
    rig.controller.irSample(0.3f, rig.now);
  }
  CHECK(stopped(rig.controller.step(rig.now, {})));  // controller itself stalled
  CHECK(rig.controller.state() == State::SensorFault);
}

void lightHysteresis() {
  Config config;
  config.light_win = 1;
  Rig rig(config);
  rig.start();
  for (int i = 0; i < 159; ++i) rig.tick();
  CHECK(rig.controller.state() == State::InitialDrive);
  CHECK(rig.tick().linear == 0.9);
  CHECK(rig.controller.state() == State::Cruise);
  rig.tick(160);
  CHECK(rig.tick(160).linear > 0);  // glare boundary
  CHECK(rig.tick(161).linear > 0);
  CHECK(rig.controller.step(rig.now + 1, {}).linear > 0);  // no duplicate samples
  CHECK(stopped(rig.tick(200)));
  CHECK(rig.controller.state() == State::LightHold);
  CHECK(stopped(rig.tick(259)));
  for (int i = 0; i < 5; ++i) CHECK(stopped(rig.tick(260)));
  CHECK(rig.tick(260).linear > 0);
  CHECK(rig.controller.state() == State::Cruise);

  Controller filtered;
  for (int i = 0; i < 6; ++i) filtered.lightSample(100 * i, 50 * i);
  CHECK(filtered.averageLight() == 300);  // last five samples, excluding the first
}

void bumperRecovery() {
  for (bool beacon : {true, false}) {
    Rig rig;
    rig.start(600, 0.30f);
    if (beacon) {
      rig.tick(600, 0.30f, {false, true});
      rig.tick(600, 0.30f);
      CHECK(rig.tick(600, 0.30f).linear > 0);
    }
    CHECK(stopped(rig.tick(600, 0.30f, {true, false})));
    CHECK(rig.controller.state() == State::Back);
    for (int i = 0; i < 39; ++i) CHECK(rig.tick().linear < 0);
    CHECK(stopped(rig.tick()));
    CHECK(rig.controller.state() == (beacon ? State::BeaconSearch : State::Cruise));
  }

  Rig held;
  held.start();
  for (int i = 0; i <= 40; ++i) held.tick(600, 0, {true, true});
  CHECK(held.controller.state() == State::BumperHeld);
  CHECK(stopped(held.tick()));
}

void beaconTracking() {
  Config custom;
  custom.beacon_ratio_min = 0.12;
  custom.beacon_ratio_max = 0.18;
  custom.beacon_exit_min = 0.10;
  custom.beacon_exit_max = 0.20;
  for (int profile : {600, 1500}) {
    const float ratio = profile == 600 ? 0.12f : 0.48f;
    Rig rig(custom);
    rig.start(profile, ratio);
    CHECK(stopped(rig.tick(600, ratio, {false, true})));
    CHECK(rig.controller.state() == State::BeaconSearch);
    CHECK(stopped(rig.tick(600, ratio)));
    CHECK(rig.controller.state() == State::BeaconApproach);
    CHECK(rig.tick(600, ratio).linear == 1.0);
    CHECK(stopped(rig.tick(600, 0)));
    CHECK(rig.controller.state() == State::BeaconApproach);
    CHECK(rig.tick(600, ratio * 1.5f).linear > 0);  // recover during exit hold
    for (int i = 0; i < 24; ++i) CHECK(stopped(rig.tick()));
    CHECK(rig.controller.state() == State::BeaconApproach);
    CHECK(stopped(rig.tick()));
    CHECK(rig.controller.state() == State::BeaconSearch);
  }
}

void beaconTimeout() {
  Config config;
  config.turn_right_positive = false;
  Rig rig(config);
  rig.start();
  rig.tick(600, 0, {false, true});
  CHECK(rig.tick().angular == -1.0);
  for (int i = 1; i < 125; ++i) rig.tick();
  CHECK(rig.controller.state() == State::BeaconSearch);
  CHECK(stopped(rig.tick()));
  CHECK(rig.controller.state() == State::BeaconTimeout);
  CHECK(stopped(rig.tick(600, 0.29f, {false, true})));
}

void beaconSignalWithoutLock() {
  Rig rig;
  rig.start(600, 0.2f);
  rig.tick(600, 0.2f, {false, true});
  CHECK(rig.tick(600, 0.2f).linear == 0.85);
  CHECK(rig.tick(600, 0.1f).linear == 0.45);
  // A persistent, off-target reading must not extend the search deadline.
  for (int i = 0; i < 124; ++i) rig.tick(600, 0.1f);
  CHECK(rig.controller.state() == State::BeaconTimeout);
  CHECK(stopped(rig.tick(600, 0.1f)));
}

void invalidConfiguration() {
  for (int i = 0; i < 6; ++i) {
    Config cfg;
    switch (i) {
      case 0: cfg.glare_factor = 1; break;
      case 1: cfg.light_win = 0; break;
      case 2: cfg.light_bright_thresh = cfg.light_dark_thresh; break;
      case 3: cfg.beacon_exit_max = 0.25; break;
      case 4: cfg.sensor_timeout_sec = 0.05; break;
      case 5: cfg.fwd_trim_left = std::numeric_limits<double>::infinity(); break;
    }
    bool rejected = false;
    try {
      Controller invalid(cfg);
    } catch (const std::invalid_argument&) {
      rejected = true;
    }
    CHECK(rejected);
  }
}

}  // namespace

int main() {
  try {
    startupAndDisarm();
    telemetryFaults();
    lightHysteresis();
    bumperRecovery();
    beaconTracking();
    beaconTimeout();
    beaconSignalWithoutLock();
    invalidConfiguration();
    std::cout << "Navigation tests passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "Navigation test failed: " << error.what() << '\n';
    return 1;
  }
}
