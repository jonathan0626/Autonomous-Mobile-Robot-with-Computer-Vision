#include "mobile_robot/photo_controller.hpp"

#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>

using namespace mobile_robot::photo;

namespace {
void check(bool passed, const char* description) {
  if (!passed) {
    std::cerr << "FAILED: " << description << '\n';
    std::exit(EXIT_FAILURE);
  }
}

bool stopped(const Decision& d) { return d.linear == 0 && d.angular == 0; }

Observation subject(double area = 0.1, double x = 0.5, double y = 0.5) {
  return {false, true, true, area, x, y};
}

void defaultWorkflow() {
  Controller ctrl(Config{});
  Observation wave;
  wave.hand = true;
  for (int i = 0; i < 60; ++i) {
    check(stopped(ctrl.update(i / 30.0, {})), "default patrol disabled");
  }
  for (int i = 60; i < 64; ++i) ctrl.update(i / 30.0, wave);
  check(ctrl.phase() == Phase::Framing, "four hands activate framing by default");
  for (int i = 64; i < 80; ++i) {
    check(stopped(ctrl.update(i / 30.0, subject(0.01))), "default adjustment disabled");
  }
  for (int i = 80; i < 88; ++i) {
    const Decision d = ctrl.update(i / 30.0, subject());
    check(stopped(d) && d.capture == (i == 87), "eight consecutive smiles trigger once");
  }
}

void stationaryCapture() {
  Config cfg;
  cfg.hand_frames_required = 2;
  cfg.smile_frames_required = 2;
  cfg.cooldown_sec = 0.25;
  Controller ctrl(cfg);
  Observation wave;
  wave.hand = true;
  check(stopped(ctrl.update(0, {})), "starts stationary");
  check(ctrl.detection(0.1) == Detection::None, "settle before detecting hands");
  ctrl.update(0.25, wave);
  ctrl.update(0.5, wave);
  check(ctrl.phase() == Phase::Waiting, "ignore settling hands");
  ctrl.update(0.6, {});
  ctrl.update(0.7, wave);
  check(ctrl.phase() == Phase::Waiting, "require consecutive hands");
  ctrl.update(0.8, wave);
  check(ctrl.phase() == Phase::Framing, "hand works without patrol");
  check(!ctrl.update(0.9, subject()).capture, "first smile");
  check(!ctrl.update(1.0, subject(0.1, 0.1)).capture, "reject off-center smile");
  check(!ctrl.update(1.1, subject()).capture, "smile evidence reset");
  const auto photo = ctrl.update(1.2, subject());
  check(photo.capture && stopped(photo), "capture only while stopped");
  check(!ctrl.update(1.3, subject()).capture, "no duplicate photo");
  ctrl.update(1.5, {});
  check(ctrl.phase() == Phase::Waiting, "cooldown requires another hand");
}

void automaticCapture() {
  Config cfg;
  cfg.require_hand = false;
  cfg.smile_frames_required = 1;
  cfg.patrol_enable = true;
  Controller ctrl(cfg);
  ctrl.update(0, {});
  check(ctrl.detection(0.1) == Detection::Face, "no hand gate");
  check(ctrl.update(0.1, subject()).capture, "automatic smile capture");
  check(stopped(ctrl.update(0.2, {})), "patrol never moves in cooldown");
}

void patrol() {
  Config cfg;
  cfg.patrol_enable = true;
  cfg.pause_duration = 0.25;
  cfg.pause_settle_sec = 0.1;
  cfg.turn_duration = 0.125;
  cfg.sweep_steps = 1;
  Controller ctrl(cfg);
  ctrl.update(0, {});
  const auto turn = ctrl.update(0.25, {});
  check(turn.angular > 0 && turn.motion_until == 0.375, "bounded first turn");
  check(ctrl.detection(0.3) == Detection::None, "skip vision during patrol");
  check(stopped(ctrl.update(0.375, {})), "turn ends on deadline");
  check(ctrl.update(0.625, {}).angular < 0, "reverse after full sweep");
  check(stopped(ctrl.update(1.125, {})) && ctrl.phase() == Phase::CameraFault,
        "stale frame interrupts patrol");
  check(stopped(ctrl.update(1.2, {})) && ctrl.phase() == Phase::Waiting,
        "fresh frames restart from rest");
  check(stopped(ctrl.update(1.1, {})) && ctrl.phase() == Phase::CameraFault,
        "reject backwards clock");
}

Config tracking() {
  Config cfg;
  cfg.require_hand = false;
  cfg.auto_adjust_enable = true;
  cfg.framed_bad_frames_to_step = 2;
  cfg.approach_settle_sec = 0.2;
  cfg.smile_frames_required = 1;
  return cfg;
}

void adjustments() {
  auto cfg = tracking();
  cfg.approach_max_steps = 1;
  Controller ctrl(cfg);
  ctrl.update(0, {});
  for (int i = 1; i <= 20; ++i) {
    check(stopped(ctrl.update(i * 0.01, {})), "never advance on lost subject");
  }
  int tick = 20;
  for (auto obs : {subject(0.5), subject(0.1, 0.8), subject(0.1, 0.5, 0.1),
                   subject(std::numeric_limits<double>::quiet_NaN())}) {
    for (int i = 0; i < 2; ++i) {
      check(stopped(ctrl.update(++tick * 0.01, obs)),
            "no forward fallback for invalid or uncorrectable pose");
    }
  }
  const auto distant = subject(0.01);
  check(stopped(ctrl.update(0.3, distant)), "wait for consistent distance");
  check(ctrl.update(0.4, distant).linear > 0, "start approach");
  check(ctrl.detection(0.41) == Detection::Position, "track face while moving");
  check(stopped(ctrl.update(0.45, {})), "stop immediately on lost target");
  check(ctrl.phase() == Phase::Settling, "settle after interrupted motion");
  check(!ctrl.update(0.5, subject()).capture, "no captures while settling");
  ctrl.update(0.7, {});
  ctrl.update(0.8, distant);
  check(stopped(ctrl.update(0.9, distant)), "respect adjustment budget");
  check(ctrl.update(1.0, subject()).capture, "budget does not block capture");
}

void cameraRecovery() {
  Config cfg = tracking();
  cfg.approach_max_steps = 1;
  Controller ctrl(cfg);
  ctrl.update(0.0, {});
  const auto distant = subject(0.01);
  ctrl.update(0.1, distant);
  check(ctrl.update(0.2, distant, 0.08).linear > 0, "start one approach step");
  check(stopped(ctrl.update(0.65, distant, 0.4)) && ctrl.phase() == Phase::CameraFault,
        "watchdog includes camera and inference latency");
  ctrl.update(0.7, {});
  ctrl.update(0.8, distant);
  check(stopped(ctrl.update(0.9, distant)), "camera fault does not renew step budget");
  check(ctrl.update(1.0, subject()).capture, "permit capture after recovery");
  ctrl.cameraFault();
  ctrl.update(1.1, {});
  check(ctrl.phase() == Phase::Cooldown && !ctrl.update(1.2, subject()).capture,
        "camera fault does not bypass cooldown");
  check(stopped(ctrl.update(1.3, subject(), 0.5)) && ctrl.phase() == Phase::CameraFault,
        "reject slow frame even without an update gap");
}

void optInAndAbort() {
  Config cfg = tracking();
  cfg.require_hand = true;
  cfg.pause_settle_sec = 0;
  cfg.hand_frames_required = 1;
  cfg.align_enable = true;
  cfg.retreat_enable = true;
  cfg.abort_no_person_frames = 2;
  Controller ctrl(cfg);
  Observation wave;
  wave.hand = true;
  ctrl.update(0, {});
  ctrl.update(0.1, wave);
  ctrl.update(0.2, subject(0.1, 0.2));
  check(stopped(ctrl.update(0.3, subject(0.1, 0.8))), "debounce direction changes");
  check(ctrl.update(0.4, subject(0.1, 0.8)).angular < 0, "opt-in alignment");
  check(stopped(ctrl.update(0.49, {})), "lost face during alignment");
  ctrl.update(0.7, {});
  ctrl.update(0.8, {});
  check(ctrl.phase() == Phase::Waiting, "abort counts losses across settling");
  ctrl.update(0.9, wave);
  ctrl.update(1.0, subject(0.5));
  check(ctrl.update(1.1, subject(0.5)).linear < 0, "opt-in retreat");
  check(stopped(ctrl.update(1.4, subject(0.5))), "step deadline stops retreat");
}

void invalidConfig() {
  for (int i = 0; i < 4; ++i) {
    Config cfg;
    if (i == 0) cfg.approach_speed = std::numeric_limits<double>::quiet_NaN();
    if (i == 1) cfg.frame_timeout_sec = 0.0;
    if (i == 2) cfg.smile_frames_required = -1;
    if (i == 3) cfg.face_area_max_ratio = cfg.face_area_min_ratio;
    try {
      cfg.validate();
      check(false, "unsafe configuration accepted");
    } catch (const std::invalid_argument&) {}
  }
}
}  // namespace

int main() {
  defaultWorkflow();
  stationaryCapture();
  automaticCapture();
  patrol();
  adjustments();
  cameraRecovery();
  optInAndAbort();
  invalidConfig();
  std::cout << "Photo controller checks passed\n";
}
