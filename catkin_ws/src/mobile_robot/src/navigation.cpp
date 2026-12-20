#include "mobile_robot/navigation.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace mobile_robot {
namespace navigation {
namespace {

constexpr Millis kInitialMs = 8000;
constexpr Millis kBackMs = 2000;
constexpr Millis kSearchMs = 6284;
constexpr Millis kExitHoldMs = 1200;
constexpr float kNoiseFloor = 0.05f;

bool stopped(State state) {
  return state == State::WaitStart || state == State::SensorFault ||
         state == State::BeaconTimeout || state == State::BumperHeld;
}

// Compare at the precision of the Float32 sensor message, including endpoints.
bool inside(float value, double low, double high) {
  return value >= static_cast<float>(low) && value <= static_cast<float>(high);
}

}  // namespace

const char* stateName(State state) {
  switch (state) {
    case State::WaitStart: return "WAIT_START";
    case State::InitialDrive: return "PRE_CALIB_FWD";
    case State::Cruise: return "CRUISE";
    case State::LightHold: return "LIGHT_HOLD";
    case State::Back: return "BACK";
    case State::BeaconSearch: return "BEACON_SEARCH";
    case State::BeaconApproach: return "BEACON_APPROACH";
    case State::SensorFault: return "SENSOR_FAULT";
    case State::BumperHeld: return "BUMPER_HELD";
    case State::BeaconTimeout: return "BEACON_TIMEOUT";
  }
  return "UNKNOWN";
}

Controller::Controller(Config config) : config_(config) {
  if (!(config.light_win >= 1 && config.light_win <= 100 &&
        0 < config.light_bright_thresh &&
        config.light_bright_thresh < config.light_dark_thresh &&
        config.light_dark_thresh <= 1023 &&
        config.glare_factor >= 0 && config.glare_factor < 1)) {
    throw std::invalid_argument("Invalid light window, ADC thresholds or glare factor");
  }
  if (!(config.beacon_exit_min >= 0.05 &&
        config.beacon_exit_min <= config.beacon_ratio_min &&
        config.beacon_ratio_min < config.beacon_ratio_max &&
        config.beacon_ratio_max <= config.beacon_exit_max &&
        config.beacon_exit_max <= 1.0)) {
    throw std::invalid_argument("Invalid beacon ratio windows");
  }
  if (!(std::abs(config.fwd_trim_left) <= 1.0 &&
        config.sensor_timeout_sec >= 0.10 && config.sensor_timeout_sec <= 5.0)) {
    // A 20 Hz receiver needs more than one 50 ms period before timing out.
    throw std::invalid_argument("Expected |fwd_trim_left| <= 1 and sensor_timeout_sec in [0.1, 5]");
  }
  timeout_ms_ = std::lround(config.sensor_timeout_sec * 1000);
}

void Controller::resetSensors() {
  light_time_ = ir_time_ = last_step_ = -1;
  window_.clear();
  light_avg_ = light_sum_ = bright_count_ = dark_count_ = 0;
  light_on_ = false;
  ir_ = best_ir_ = 0.0f;
  beacon_mode_ = false;
  lost_at_ = -1;
}

void Controller::enter(State next, Millis now) {
  state_ = next;
  entered_ = now;
  lost_at_ = -1;
  if (next == State::BeaconSearch) {
    best_ir_ = 0.0f;
    best_time_ = now;
  }
  if (stopped(next)) resetSensors();
}

bool Controller::fresh(Millis now) const {
  return light_time_ >= 0 && ir_time_ >= 0 &&
         now >= light_time_ && now >= ir_time_ &&
         now - light_time_ < timeout_ms_ && now - ir_time_ < timeout_ms_;
}

bool Controller::acceptSample(Millis now, Millis previous, bool valid) {
  // A new sample arriving just before step() must not conceal an interruption.
  const bool gap = previous >= 0 && (now < previous || now - previous >= timeout_ms_);
  if (!valid || now < 0 || gap) {
    if (!stopped(state_)) enter(State::SensorFault, now);
    else resetSensors();
    return valid && now >= 0;
  }
  return true;
}

void Controller::lightSample(int adc, Millis now) {
  if (!acceptSample(now, light_time_, adc >= 0 && adc <= 1023)) return;
  light_time_ = now;
  light_sum_ += adc;
  window_.push_back(adc);
  if (window_.size() > static_cast<std::size_t>(config_.light_win)) {
    light_sum_ -= window_.front();
    window_.pop_front();
  }
  light_avg_ = light_sum_ / static_cast<int>(window_.size());

  // Lower ADC means brighter. Use a fraction of the *bright* threshold so
  // filtering glare never removes the entire detection band (e.g. 161..200).
  const bool glare = config_.glare_factor > 0 &&
                     light_avg_ <= config_.light_bright_thresh * config_.glare_factor;
  const bool bright = !glare && light_avg_ <= config_.light_bright_thresh;
  bright_count_ = bright ? std::min(2, bright_count_ + 1) : 0;
  dark_count_ = light_avg_ >= config_.light_dark_thresh ? std::min(6, dark_count_ + 1) : 0;
  if (bright_count_ == 2) light_on_ = true;
  if (dark_count_ == 6) light_on_ = false;
}

void Controller::irSample(float ratio, Millis now) {
  if (!acceptSample(now, ir_time_, ratio >= 0.0f && ratio <= 1.0f)) return;
  ir_ = ir_time_ < 0 ? ratio : 0.5f * (ratio + ir_);
  ir_time_ = now;
}

bool Controller::start(int profile, Millis now, Switches inputs) {
  if (!stopped(state_) || !fresh(now) || inputs.bumped || inputs.force_beacon ||
      (profile != 600 && profile != 1500)) return false;
  use_1500_ = profile == 1500;
  last_step_ = now;
  enter(State::InitialDrive, now);
  return true;
}

void Controller::stop() {
  enter(State::WaitStart, 0);
}

Command Controller::seekBeacon(Millis now) {
  if (state_ == State::BeaconApproach) {
    const bool locked = use_1500_
        ? inside(ir_, 0.37, 0.50)
        : inside(ir_, config_.beacon_exit_min, config_.beacon_exit_max);
    if (!locked) {
      if (lost_at_ < 0) lost_at_ = now;
      if (now - lost_at_ >= kExitHoldMs) enter(State::BeaconSearch, now);
      return {};  // hold the lock, not the forward command
    }
    lost_at_ = -1;
    return {1.0, -config_.fwd_trim_left};
  }

  const bool found = use_1500_
      ? inside(ir_, 0.38, 0.48)
      : inside(ir_, config_.beacon_ratio_min, config_.beacon_ratio_max);
  if (found) {
    enter(State::BeaconApproach, now);
    return {};
  }
  if (now - entered_ >= kSearchMs) {
    // The old fallback state had no handler and fell through to blind cruise.
    enter(State::BeaconTimeout, now);
    return {};
  }
  if (ir_ < kNoiseFloor) return {0.0, config_.turn_right_positive ? 1.0 : -1.0};
  if (ir_ > best_ir_ || now - best_time_ >= 3000) {
    best_ir_ = ir_;
    best_time_ = now;
  }
  return {ir_ >= best_ir_ * 0.95f ? 0.85 : 0.45, -config_.fwd_trim_left};
}

Command Controller::step(Millis now, Switches inputs) {
  if (stopped(state_)) return {};
  if (!fresh(now) || now < last_step_ || now - last_step_ >= timeout_ms_) {
    enter(State::SensorFault, now);
    return {};
  }
  last_step_ = now;

  // A contact edge always cancels forward motion in this tick. Reversing
  // cannot be extended indefinitely by a stuck active-low switch.
  if (state_ == State::Back) {
    if (now - entered_ < kBackMs) return {-0.25, 0.0};
    if (inputs.bumped) enter(State::BumperHeld, now);
    else enter(beacon_mode_ ? State::BeaconSearch : State::Cruise, now);
    return {};
  }
  if (inputs.bumped) {
    enter(State::Back, now);
    return {};
  }
  if (!beacon_mode_ && inputs.force_beacon) {
    beacon_mode_ = true;
    enter(State::BeaconSearch, now);
    return {};
  }
  if (beacon_mode_) return seekBeacon(now);

  if (state_ == State::InitialDrive && now - entered_ >= kInitialMs)
    enter(State::Cruise, now);
  if (state_ == State::Cruise && light_on_) enter(State::LightHold, now);
  if (state_ == State::LightHold && !light_on_) enter(State::Cruise, now);
  if (state_ == State::InitialDrive || state_ == State::Cruise)
    return {0.90, -config_.fwd_trim_left};
  return {};
}

}  // namespace navigation
}  // namespace mobile_robot
