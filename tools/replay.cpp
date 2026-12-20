// Reproducible monitor data. Only the observations are scripted: all states,
// velocities, stops and capture decisions come from the robot controllers.
#include "mobile_robot/navigation.hpp"
#include "mobile_robot/photo_controller.hpp"

#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace {
namespace nav = mobile_robot::navigation;
namespace photo = mobile_robot::photo;

void sample(int ms, const char* state, double linear, double angular,
            int light, double ir, const char* event) {
  if (ms != 0) std::cout << ",\n";
  std::cout << "    [" << ms << ",\"" << state << "\"," << linear << ',' << angular << ',';
  if (light < 0) std::cout << "null,null";
  else std::cout << light << ',' << ir;
  std::cout << ",\"" << event << "\"]";
}

void navigationReplay() {
  nav::Controller controller;
  bool held = false, recovered = false, approached = false;
  for (int ms = 0; ms <= 20500; ms += 100) {
    const bool connected = ms < 19000;
    const int light = (ms >= 9000 && ms < 10000) ? 180 : 550;
    const float ir = ms < 15300 || (ms >= 17000 && ms < 17500) ? 0.0f : 0.295f;
    const nav::Switches switches{ms == 11200, ms == 13700};
    if (connected) {
      controller.lightSample(light, ms);
      controller.irSample(ir, ms);
    }
    const auto previous = controller.state();
    if (ms == 500 && !controller.start(600, ms, switches))
      throw std::runtime_error("Navigation replay could not arm");
    const auto command = controller.step(ms, switches);
    const auto state = controller.state();

    const char* event = "";
    if (ms == 0) event = "Waiting for start";
    if (ms == 500) event = "600 profile armed";
    if (ms == 9000) event = "Bright target";
    if (ms == 10000) event = "Target cleared";
    if (switches.bumped) event = "Bumper pressed";
    if (switches.force_beacon) event = "Beacon mode selected";
    if (ms == 15300) event = "IR signal detected";
    if (ms == 17000) event = "IR interrupted";
    if (ms == 17500) event = "IR restored";
    if (ms == 19000) event = "Sensor stream disconnected";
    if (state != previous) {
      if (state == nav::State::LightHold) event = "Light threshold confirmed";
      if (state == nav::State::BeaconApproach) event = "Beacon locked";
      if (state == nav::State::SensorFault) event = "Sensor timeout";
      if (previous == nav::State::Back && state == nav::State::Cruise) {
        event = "Recovery complete";
        recovered = true;
      }
    }
    held |= state == nav::State::LightHold;
    approached |= state == nav::State::BeaconApproach && command.linear > 0;
    sample(ms, nav::stateName(state), command.linear, command.angular,
           connected ? light : -1, ir, event);
  }
  if (!held || !recovered || !approached || controller.state() != nav::State::SensorFault)
    throw std::runtime_error("Navigation replay missed an expected phase");
}

void photoReplay() {
  photo::Config config;
  config.patrol_enable = true;
  config.auto_adjust_enable = true;
  config.pause_duration = 1.2;
  photo::Controller controller(config);
  bool patrolled = false, adjusted = false;
  int captures = 0;
  for (int ms = 0; ms <= 8900; ms += 100) {
    const double now = ms / 1000.0;
    const auto detection = controller.detection(now);
    photo::Observation observation;
    observation.hand = detection == photo::Detection::Hand && ms >= 2000 && ms < 2500;
    if (detection == photo::Detection::Face || detection == photo::Detection::Position) {
      observation.face = ms >= 2900;
      observation.area = ms < 4600 ? 0.015 : 0.08;
      observation.smile = detection == photo::Detection::Face && ms >= 5500;
    }

    const auto previous = controller.phase();
    const auto decision = controller.update(now, observation);
    const char* event = "";
    if (ms == 0) event = "Camera ready";
    if (ms == 2000) event = "Hand detected";
    if (ms == 2900) event = "Face too small";
    if (ms == 5500) event = "Smile detected";
    if (controller.phase() != previous) {
      if (controller.phase() == photo::Phase::Turning) event = "Patrol turn";
      if (controller.phase() == photo::Phase::Adjusting) event = "Framing adjustment";
      if (controller.phase() == photo::Phase::Settling) event = "Motion stopped";
      if (controller.phase() == photo::Phase::Framing)
        event = previous == photo::Phase::Settling ? "Framing resumed" : "Hand confirmed";
      if (previous == photo::Phase::Cooldown) event = "Ready again";
    }
    if (decision.capture) {
      event = "Capture triggered";
      ++captures;
    }
    patrolled |= controller.phase() == photo::Phase::Turning;
    adjusted |= controller.phase() == photo::Phase::Adjusting;
    sample(ms, photo::name(controller.phase()), decision.linear, decision.angular, -1, 0, event);
  }
  if (!patrolled || !adjusted || captures != 1)
    throw std::runtime_error("Photo replay missed an expected phase");
}

}  // namespace

int main() {
  try {
    std::cout << std::setprecision(6) << "window.roverTraces = {\n  \"navigation\": [\n";
    navigationReplay();
    std::cout << "\n  ],\n  \"photo\": [\n";
    photoReplay();
    std::cout << "\n  ]\n};\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
