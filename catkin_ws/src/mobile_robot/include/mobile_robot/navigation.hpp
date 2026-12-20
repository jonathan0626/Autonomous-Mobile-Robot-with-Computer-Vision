#ifndef MOBILE_ROBOT_NAVIGATION_HPP
#define MOBILE_ROBOT_NAVIGATION_HPP

#include <cstdint>
#include <deque>

namespace mobile_robot {
namespace navigation {

// All timestamps are milliseconds from one monotonic clock. No ROS or GPIO
// dependencies here: a captured sensor trace can drive the same controller.
using Millis = std::int64_t;
enum class State {
  WaitStart, InitialDrive, Cruise, LightHold, Back, BeaconSearch,
  BeaconApproach, SensorFault, BumperHeld, BeaconTimeout
};

const char* stateName(State state);

struct Config {
  int light_win = 5;
  int light_bright_thresh = 200;
  int light_dark_thresh = 260;
  double glare_factor = 0.80;
  double fwd_trim_left = 0.05;
  bool turn_right_positive = true;
  double beacon_ratio_min = 0.27;
  double beacon_ratio_max = 0.32;
  double beacon_exit_min = 0.24;
  double beacon_exit_max = 0.35;
  double sensor_timeout_sec = 0.30;
};

struct Switches {
  bool bumped = false;
  bool force_beacon = false;
};

struct Command {
  double linear = 0.0;
  double angular = 0.0;
};

class Controller {
 public:
  explicit Controller(Config config = {});
  void lightSample(int adc, Millis now);
  void irSample(float ratio, Millis now);
  bool start(int profile, Millis now, Switches inputs);
  void stop();
  Command step(Millis now, Switches inputs);

  State state() const { return state_; }
  int averageLight() const { return light_avg_; }
  float filteredIr() const { return ir_; }

 private:
  bool fresh(Millis now) const;
  bool acceptSample(Millis now, Millis previous, bool valid);
  void resetSensors();
  void enter(State next, Millis now);
  Command seekBeacon(Millis now);

  const Config config_;
  Millis timeout_ms_;
  State state_ = State::WaitStart;
  Millis entered_ = 0;
  Millis last_step_ = -1;
  bool beacon_mode_ = false;
  bool use_1500_ = false;

  Millis light_time_ = -1;
  std::deque<int> window_;
  int light_sum_ = 0;
  int light_avg_ = 0;
  int bright_count_ = 0;
  int dark_count_ = 0;
  bool light_on_ = false;

  Millis ir_time_ = -1;
  float ir_ = 0.0f;
  float best_ir_ = 0.0f;
  Millis best_time_ = 0;
  Millis lost_at_ = -1;
};

}  // namespace navigation
}  // namespace mobile_robot

#endif
