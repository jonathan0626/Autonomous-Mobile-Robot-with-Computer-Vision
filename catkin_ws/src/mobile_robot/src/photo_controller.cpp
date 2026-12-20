#include "mobile_robot/photo_controller.hpp"

#include <cmath>
#include <stdexcept>

namespace mobile_robot {
namespace photo {
namespace {
bool unit(double v) { return v >= 0.0 && v <= 1.0; }
bool positive(double v) { return v > 0.0 && std::isfinite(v); }
bool duration(double v) { return v >= 0.0 && std::isfinite(v); }

bool validFace(const Observation& obs) {
  return obs.face && obs.area > 0 && unit(obs.area) && unit(obs.x) && unit(obs.y);
}
}  // namespace

void Config::validate() const {
  if (!unit(face_area_min_ratio) || !unit(face_area_max_ratio) ||
      face_area_min_ratio >= face_area_max_ratio ||
      !(face_center_margin >= 0.0 && face_center_margin <= 0.5)) {
    throw std::invalid_argument("Invalid face area or center thresholds");
  }
  if (hand_frames_required < 1 || smile_frames_required < 1 ||
      framed_bad_frames_to_step < 1 || abort_no_person_frames < 1 ||
      sweep_steps < 1 || approach_max_steps < 0) {
    throw std::invalid_argument("Invalid photo frame counts or step limits");
  }
  if (!positive(frame_timeout_sec) || !duration(cooldown_sec) ||
      !positive(turn_duration) || !positive(pause_duration) ||
      !duration(pause_settle_sec) || !positive(approach_step_sec) ||
      !duration(approach_settle_sec) || !positive(align_step_sec) ||
      (patrol_enable && require_hand && pause_settle_sec >= pause_duration)) {
    throw std::invalid_argument("Invalid photo timing or patrol settling interval");
  }
  if (!unit(turn_speed) || !unit(align_ang_speed) || !unit(retreat_speed) ||
      !unit(approach_speed)) {
    throw std::invalid_argument("Photo speed magnitudes must be finite and within [0, 1]");
  }
}

const char* name(Phase phase) {
  switch (phase) {
    case Phase::Waiting: return "WAIT_HAND";
    case Phase::Turning: return "PATROL_TURN";
    case Phase::Framing: return "WAIT_SMILE";
    case Phase::Adjusting: return "ADJUSTING";
    case Phase::Settling: return "SETTLING";
    case Phase::Cooldown: return "COOLDOWN";
    case Phase::CameraFault: return "CAMERA_FAULT";
  }
  return "UNKNOWN";
}

Controller::Controller(const Config& config) : cfg_(config) {
  cfg_.validate();
}

void Controller::frame() {
  phase_ = Phase::Framing;
  hands_ = smiles_ = missing_ = corrections_ = 0;
  action_ = Action::Stop;
}

void Controller::wait(double now) {
  frame();
  if (cfg_.require_hand) {
    phase_ = Phase::Waiting;
    deadline_ = now + cfg_.pause_duration;
    hand_ready_ = now + cfg_.pause_settle_sec;
  }
}

void Controller::cameraFault() {
  phase_ = Phase::CameraFault;
  action_ = Action::Stop;
  sweep_count_ = 0;
  turn_dir_ = 1;
}

Detection Controller::detection(double now) const {
  if (phase_ == Phase::Waiting && now >= hand_ready_ &&
      (!cfg_.patrol_enable || now < deadline_)) {
    return Detection::Hand;
  }
  // Continue to check the target during a movement, but never capture mid-step.
  if (phase_ == Phase::Framing) return Detection::Face;
  if (phase_ == Phase::Adjusting) return Detection::Position;
  return Detection::None;
}

Decision Controller::patrol(double now, bool hand) {
  if (phase_ == Phase::Turning && now >= deadline_) {
    if (++sweep_count_ == cfg_.sweep_steps) {
      sweep_count_ = 0;
      turn_dir_ *= -1;
    }
    wait(now);
    return {};
  }
  if (phase_ == Phase::Waiting && cfg_.patrol_enable && now >= deadline_) {
    phase_ = Phase::Turning;
    deadline_ = now + cfg_.turn_duration;
    hands_ = 0;
  }
  if (phase_ == Phase::Turning) {
    return {0.0, cfg_.turn_speed * turn_dir_, false, deadline_};
  }
  hands_ = (now >= hand_ready_ && hand) ? hands_ + 1 : 0;
  if (hands_ >= cfg_.hand_frames_required) {
    steps_ = 0;
    frame();
  }
  return {};
}

Controller::Action Controller::correction(const Observation& obs) const {
  if (!validFace(obs)) return Action::Stop;
  if (obs.area > cfg_.face_area_max_ratio) {
    return cfg_.retreat_enable ? Action::Reverse : Action::Stop;
  }
  if (std::abs(obs.x - 0.5) > cfg_.face_center_margin) {
    if (!cfg_.align_enable) return Action::Stop;
    return obs.x < 0.5 ? Action::Left : Action::Right;
  }
  if (std::abs(obs.y - 0.5) > cfg_.face_center_margin) return Action::Stop;
  return obs.area < cfg_.face_area_min_ratio ? Action::Forward : Action::Stop;
}

Decision Controller::motion() const {
  Decision out;
  out.motion_until = deadline_;
  switch (action_) {
    case Action::Forward: out.linear = cfg_.approach_speed; break;
    case Action::Reverse: out.linear = -cfg_.retreat_speed; break;
    case Action::Left: out.angular = cfg_.align_ang_speed; break;
    case Action::Right: out.angular = -cfg_.align_ang_speed; break;
    case Action::Stop: break;
  }
  return out;
}

Decision Controller::adjust(double now, const Observation& obs) {
  const bool visible = validFace(obs);
  if (visible) {
    missing_ = 0;
  } else if (cfg_.abort_on_fail && ++missing_ >= cfg_.abort_no_person_frames) {
    wait(now);
    return {};
  }
  const Action next = correction(obs);
  if (phase_ == Phase::Adjusting) {
    if (now < deadline_ && action_ == next) return motion();
    phase_ = Phase::Settling;
    deadline_ = now + cfg_.approach_settle_sec;
    action_ = Action::Stop;
    return {};
  }

  const bool framed = visible && obs.area >= cfg_.face_area_min_ratio &&
      obs.area <= cfg_.face_area_max_ratio &&
      std::abs(obs.x - 0.5) <= cfg_.face_center_margin &&
      std::abs(obs.y - 0.5) <= cfg_.face_center_margin;
  smiles_ = (framed && obs.smile) ? smiles_ + 1 : 0;
  if (smiles_ >= cfg_.smile_frames_required) {
    phase_ = Phase::Cooldown;
    cooldown_until_ = now + cfg_.cooldown_sec;
    steps_ = 0;
    return {0.0, 0.0, true, 0.0};
  }

  // Only repeated evidence of the *same* correctable error may start a step.
  if (!cfg_.auto_adjust_enable || steps_ >= cfg_.approach_max_steps) return {};
  if (next != action_) corrections_ = 0;
  action_ = next;
  if (next == Action::Stop || ++corrections_ < cfg_.framed_bad_frames_to_step) return {};

  ++steps_;
  corrections_ = 0;
  phase_ = Phase::Adjusting;
  const bool turn = action_ == Action::Left || action_ == Action::Right;
  deadline_ = now + (turn ? cfg_.align_step_sec : cfg_.approach_step_sec);
  return motion();
}

Decision Controller::update(double now, const Observation& obs, double frame_age) {
  if (!std::isfinite(now) || !duration(frame_age) || frame_age >= cfg_.frame_timeout_sec ||
      (phase_ != Phase::CameraFault &&
       (now < last_update_ || now - last_frame_ >= cfg_.frame_timeout_sec))) {
    cameraFault();
    return {};
  }
  last_update_ = now;
  last_frame_ = now - frame_age;
  switch (phase_) {
    case Phase::CameraFault:
      // A reconnect is not a new photo request. Preserve the cooldown and step budget.
      if (now < cooldown_until_) phase_ = Phase::Cooldown;
      else wait(now);
      break;
    case Phase::Waiting:
    case Phase::Turning:
      return patrol(now, obs.hand);
    case Phase::Framing:
    case Phase::Adjusting:
      return adjust(now, obs);
    case Phase::Settling:
      if (now >= deadline_) phase_ = Phase::Framing;
      break;
    case Phase::Cooldown:
      if (now >= cooldown_until_) wait(now);
      break;
  }
  return {};
}

}  // namespace photo
}  // namespace mobile_robot
