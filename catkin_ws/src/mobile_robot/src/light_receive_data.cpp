#include "mobile_robot/navigation.hpp"

#include <geometry_msgs/Twist.h>
#include <ros/ros.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Int16.h>
#include <std_msgs/String.h>

#if defined(MOBILE_ROBOT_HAS_WIRINGPI) && MOBILE_ROBOT_HAS_WIRINGPI
#include <wiringPi.h>
#endif

#include <chrono>
#include <csignal>
#include <cstdlib>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <unistd.h>

namespace {
namespace nav = mobile_robot::navigation;

volatile std::sig_atomic_t stop_requested = 0;

void requestStop(int) {
  stop_requested = 1;
}

nav::Millis nowMs() {
  using namespace std::chrono;
  return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}

class Terminal {
 public:
  Terminal() {
    if (!isatty(STDIN_FILENO) || tcgetattr(STDIN_FILENO, &original_) != 0) return;
    termios mode = original_;
    mode.c_lflag &= ~(ICANON | ECHO);
    mode.c_cc[VMIN] = 0;
    mode.c_cc[VTIME] = 0;
    active_ = tcsetattr(STDIN_FILENO, TCSAFLUSH, &mode) == 0;
  }

  ~Terminal() {
    if (active_) tcsetattr(STDIN_FILENO, TCSANOW, &original_);
  }

  int readKey() const {
    if (!active_) return -1;
    // A left-arrow sequence ends with 'D'. Only accept a single, deliberate
    // start key. Always honor a stop or quit in buffered input.
    unsigned char keys[64];
    const ssize_t count = read(STDIN_FILENO, keys, sizeof(keys));
    if (count == 1) return keys[0];
    for (ssize_t i = 0; i < count; ++i) {
      if (keys[i] == 'q' || keys[i] == 'Q') return 'q';
      if (keys[i] == 'x' || keys[i] == 'X' || keys[i] == ' ') return 'x';
    }
    return -1;
  }

 private:
  termios original_{};
  bool active_ = false;
};

class SwitchPanel {
 public:
  SwitchPanel(bool dry_run, int pull) : dry_run_(dry_run) {
    if (pull != 0 && pull != 1) throw std::invalid_argument("bump_pull must be 0 or 1");
    if (dry_run_) return;
#if defined(MOBILE_ROBOT_HAS_WIRINGPI) && MOBILE_ROBOT_HAS_WIRINGPI
    setenv("WIRINGPI_GPIOMEM", "1", 0);
    if (wiringPiSetupGpio() != 0) throw std::runtime_error("wiringPiSetupGpio failed");
    for (int pin : {kBumpRight, kBumpLeft, kBeacon}) {
      pinMode(pin, INPUT);
      pullUpDnControl(pin, pull ? PUD_UP : PUD_OFF);
    }
#else
    throw std::runtime_error("GPIO unavailable. Rebuild with wiringPi or use _dry_run:=true");
#endif
  }

  nav::Switches read() const {
#if defined(MOBILE_ROBOT_HAS_WIRINGPI) && MOBILE_ROBOT_HAS_WIRINGPI
    if (!dry_run_) {
      return {digitalRead(kBumpRight) == LOW || digitalRead(kBumpLeft) == LOW,
              digitalRead(kBeacon) == LOW};
    }
#endif
    return {};
  }

 private:
  static constexpr int kBumpRight = 17;  // BCM, active low
  static constexpr int kBumpLeft = 27;
  static constexpr int kBeacon = 23;     // Mode selector, not an emergency stop
  const bool dry_run_;
};

template <class T>
void readSetting(const ros::NodeHandle& params, const char* name, T& value,
                 const ros::NodeHandle* legacy = nullptr) {
  // Launch files set private parameters; preserve legacy node-namespace values.
  const ros::NodeHandle* source = params.hasParam(name) ? &params : legacy;
  if (source == nullptr || (source == legacy && !source->hasParam(name))) return;
  if (!source->getParam(name, value))
    throw std::invalid_argument(std::string("Invalid parameter type: ") + name);
}

nav::Config readConfig(const ros::NodeHandle& nh, const ros::NodeHandle& params) {
  nav::Config cfg;
  readSetting(params, "light_bright_thresh", cfg.light_bright_thresh, &nh);
  readSetting(params, "light_dark_thresh", cfg.light_dark_thresh, &nh);
  readSetting(params, "light_win", cfg.light_win, &nh);
  readSetting(params, "glare_factor", cfg.glare_factor, &nh);
  readSetting(params, "fwd_trim_left", cfg.fwd_trim_left, &nh);
  readSetting(params, "turn_right_positive", cfg.turn_right_positive, &nh);
  readSetting(params, "beacon_ratio_min", cfg.beacon_ratio_min, &nh);
  readSetting(params, "beacon_ratio_max", cfg.beacon_ratio_max, &nh);
  readSetting(params, "beacon_exit_min", cfg.beacon_exit_min, &nh);
  readSetting(params, "beacon_exit_max", cfg.beacon_exit_max, &nh);
  readSetting(params, "sensor_timeout_sec", cfg.sensor_timeout_sec);
  return cfg;
}

class SensorReceiver {
 public:
  SensorReceiver(ros::NodeHandle& nh, nav::Controller& controller)
      : controller_(controller),
        light_(nh.subscribe("light_data", 1, &SensorReceiver::onLight, this)),
        ir_(nh.subscribe("ir_ratio", 1, &SensorReceiver::onIr, this)) {}

 private:
  void onLight(const std_msgs::Int16::ConstPtr& message) {
    controller_.lightSample(message->data, nowMs());
  }
  void onIr(const std_msgs::Float32::ConstPtr& message) {
    controller_.irSample(message->data, nowMs());
  }

  nav::Controller& controller_;
  ros::Subscriber light_;
  ros::Subscriber ir_;
};

int run() {
  ros::NodeHandle nh;
  ros::NodeHandle params("~");
  bool dry_run = true;
  bool auto_start = false;
  int profile = 600;
  int pull = 0;
  readSetting(params, "dry_run", dry_run);
  readSetting(params, "auto_start", auto_start);
  readSetting(params, "beacon_profile", profile);
  readSetting(params, "bump_pull", pull, &nh);
  if (profile != 600 && profile != 1500)
    throw std::invalid_argument("beacon_profile must be 600 or 1500");

  nav::Controller controller(readConfig(nh, params));
  SwitchPanel panel(dry_run, pull);
  SensorReceiver sensors(nh, controller);
  ros::Publisher velocity = dry_run
      ? params.advertise<geometry_msgs::Twist>("cmd_vel_preview", 1)
      : nh.advertise<geometry_msgs::Twist>("cmd_vel", 1);
  ros::Publisher status = params.advertise<std_msgs::String>("state", 1);
  if (dry_run) ROS_WARN("Dry run: GPIO off, commands on ~cmd_vel_preview only");
  ROS_INFO("Navigation: s=600, d=1500, x/space=stop, q=quit. Start requires fresh light and IR.");

  Terminal terminal;
  ros::WallRate rate(20.0);
  while (ros::ok() && !stop_requested) {
    ros::spinOnce();
    const nav::Millis now = nowMs();
    const nav::Switches switches = panel.read();
    const int key = terminal.readKey();
    if (key == 'q' || key == 'Q') break;
    if (key == 'x' || key == 'X' || key == ' ') {
      auto_start = false;
      controller.stop();
    } else if (key == 's' || key == 'S' || key == 'd' || key == 'D') {
      auto_start = false;
      profile = (key == 's' || key == 'S') ? 600 : 1500;
      if (!controller.start(profile, now, switches))
        ROS_WARN("Start refused: check sensor freshness, switches and current state");
    } else if (auto_start && controller.start(profile, now, switches)) {
      auto_start = false;  // Never automatically re-arm after a fault.
    }

    if (stop_requested || !ros::ok()) break;
    const nav::Command command = controller.step(now, switches);
    geometry_msgs::Twist twist;
    twist.linear.x = command.linear;
    twist.angular.z = command.angular;
    velocity.publish(twist);
    std_msgs::String state;
    state.data = nav::stateName(controller.state());
    status.publish(state);
    ROS_INFO_THROTTLE(1.0, "[%s] ADC=%d IR=%.3f v=%.2f w=%.2f", state.data.c_str(),
                      controller.averageLight(), controller.filteredIr(),
                      command.linear, command.angular);
    rate.sleep();
  }

  // Send the stop before ROS tears down its transports on SIGINT, SIGTERM or
  // keyboard quit. The firmware watchdog remains necessary for transport loss.
  for (int i = 0; i < 3 && ros::ok(); ++i) {
    velocity.publish(geometry_msgs::Twist());
    ros::WallDuration(0.05).sleep();
  }
  return 0;
}
}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "rpi_light_nav", ros::init_options::NoSigintHandler);
  std::signal(SIGINT, requestStop);
  std::signal(SIGTERM, requestStop);
  try {
    return run();
  } catch (const std::exception& error) {
    ROS_FATAL("Navigation startup or control failed: %s", error.what());
    return 1;
  }
}
