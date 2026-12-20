#include "mobile_robot/photo_controller.hpp"
#include "mobile_robot/photo_detector.hpp"

#include <geometry_msgs/Twist.h>
#include <ros/ros.h>
#include <std_msgs/String.h>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <mutex>
#include <stdexcept>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

namespace {
namespace photo = mobile_robot::photo;

double nowSec() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

struct Settings {
  photo::Config control;
  photo::DetectorConfig detection;
  std::string camera_device = "/dev/video0";
  std::string video_file;
  std::string face_cascade;
  std::string smile_cascade;
  std::string save_dir = "~/photos";
  int width = 1280;
  int height = 720;
  int fps = 30;
  int opencv_threads = 1;
  bool rotate180 = true;
  bool dry_run = true;
  double log_hz = 1.0;
};

template <class T>
void read(const ros::NodeHandle& nh, const char* key, T& value) {
  if (nh.hasParam(key) && !nh.getParam(key, value)) {
    throw std::invalid_argument(std::string("Invalid parameter type: ") + key);
  }
}

// Legacy launch files used 0/1 rather than XML booleans.
void read(const ros::NodeHandle& nh, const char* key, bool& value) {
  if (!nh.hasParam(key) || nh.getParam(key, value)) return;
  double number;
  if (!nh.getParam(key, number) || (number != 0 && number != 1)) {
    throw std::invalid_argument(std::string("Expected boolean: ") + key);
  }
  value = number == 1;
}

std::string cascadePath(const std::string& filename) {
  for (const std::string root : {"/usr/share/opencv4/haarcascades/",
                                 "/usr/share/opencv/haarcascades/"}) {
    if (::access((root + filename).c_str(), R_OK) == 0) return root + filename;
  }
  throw std::runtime_error("Missing " + filename + ". Install opencv-data or specify the cascade path.");
}

Settings readSettings(const ros::NodeHandle& nh) {
  Settings s;
  read(nh, "camera_device", s.camera_device);
  read(nh, "video_file", s.video_file);
  read(nh, "width", s.width);
  read(nh, "height", s.height);
  read(nh, "fps", s.fps);
  read(nh, "opencv_threads", s.opencv_threads);
  read(nh, "rotate180", s.rotate180);
  read(nh, "face_cascade", s.face_cascade);
  read(nh, "smile_cascade", s.smile_cascade);
  read(nh, "save_dir", s.save_dir);
  read(nh, "log_hz", s.log_hz);
  read(nh, "dry_run", s.dry_run);

  read(nh, "require_hand", s.control.require_hand);
  read(nh, "hand_frames_required", s.control.hand_frames_required);
  read(nh, "smile_frames_required", s.control.smile_frames_required);
  read(nh, "face_area_min_ratio", s.control.face_area_min_ratio);
  read(nh, "face_area_max_ratio", s.control.face_area_max_ratio);
  read(nh, "face_center_margin", s.control.face_center_margin);
  read(nh, "cooldown_sec", s.control.cooldown_sec);
  read(nh, "frame_timeout_sec", s.control.frame_timeout_sec);
  read(nh, "patrol_enable", s.control.patrol_enable);
  read(nh, "turn_speed", s.control.turn_speed);
  read(nh, "turn_duration", s.control.turn_duration);
  read(nh, "pause_duration", s.control.pause_duration);
  read(nh, "sweep_steps", s.control.sweep_steps);
  read(nh, "pause_settle_sec", s.control.pause_settle_sec);
  read(nh, "auto_adjust_enable", s.control.auto_adjust_enable);
  read(nh, "approach_speed", s.control.approach_speed);
  read(nh, "approach_step_sec", s.control.approach_step_sec);
  read(nh, "approach_settle_sec", s.control.approach_settle_sec);
  read(nh, "framed_bad_frames_to_step", s.control.framed_bad_frames_to_step);
  read(nh, "approach_max_steps", s.control.approach_max_steps);
  read(nh, "align_enable", s.control.align_enable);
  read(nh, "align_ang_speed", s.control.align_ang_speed);
  read(nh, "align_step_sec", s.control.align_step_sec);
  read(nh, "retreat_enable", s.control.retreat_enable);
  read(nh, "retreat_speed", s.control.retreat_speed);
  read(nh, "abort_on_fail", s.control.abort_on_fail);
  read(nh, "abort_no_person_frames", s.control.abort_no_person_frames);

  read(nh, "hand_area_min_ratio", s.detection.hand_area_min_ratio);
  read(nh, "hand_area_max_ratio", s.detection.hand_area_max_ratio);
  read(nh, "hand_center_y_max_ratio", s.detection.hand_center_y_max_ratio);
  read(nh, "motion_thresh", s.detection.motion_thresh);
  read(nh, "motion_min_pixels", s.detection.motion_min_pixels);
  read(nh, "motion_global_max_ratio", s.detection.motion_global_max_ratio);
  read(nh, "smile_scale", s.detection.smile_scale);
  read(nh, "smile_neighbors", s.detection.smile_neighbors);

  bool patrol_only_when_wait_hand = true;
  read(nh, "patrol_only_when_wait_hand", patrol_only_when_wait_hand);
  if (!patrol_only_when_wait_hand) {
    ROS_WARN("Patrol is restricted to WAIT_HAND regardless of patrol_only_when_wait_hand");
  }
  if (nh.hasParam("no_person_frames_to_step")) {
    ROS_WARN("no_person_frames_to_step is obsolete: a missing face never commands forward motion");
  }
  if (s.width < 2 || s.height < 2 || s.fps < 1 || s.opencv_threads < 1 ||
      s.log_hz < 0 || !std::isfinite(s.log_hz)) {
    throw std::invalid_argument("Invalid camera dimensions, fps, opencv_threads or log_hz");
  }
  if (!s.video_file.empty() && !s.dry_run) {
    throw std::invalid_argument("video_file requires dry_run=true");
  }
  if (s.face_cascade.empty()) {
    s.face_cascade = cascadePath("haarcascade_frontalface_default.xml");
  }
  if (s.smile_cascade.empty()) s.smile_cascade = cascadePath("haarcascade_smile.xml");
  if (s.save_dir.compare(0, 2, "~/") == 0) {
    const char* home = std::getenv("HOME");
    if (!home || !*home) throw std::invalid_argument("Set save_dir explicitly if HOME is unavailable");
    s.save_dir.replace(0, 1, home);
  }
  return s;
}

void makeDirectory(const std::string& path) {
  if (path.empty()) throw std::invalid_argument("Empty save_dir");
  for (std::size_t i = 1; i <= path.size(); ++i) {
    if (i != path.size() && path[i] != '/') continue;
    const std::string part = path.substr(0, i);
    if (::mkdir(part.c_str(), 0700) != 0 && errno != EEXIST) {
      throw std::runtime_error("Cannot create directory: " + part);
    }
  }
  struct stat info;
  if (::stat(path.c_str(), &info) != 0 || !S_ISDIR(info.st_mode) ||
      ::access(path.c_str(), W_OK | X_OK) != 0) {
    throw std::runtime_error("Not a writable directory: " + path);
  }
}

std::string savePhoto(const std::string& directory, const cv::Mat& frame) {
  std::vector<unsigned char> bytes;
  if (!cv::imencode(".jpg", frame, bytes)) {
    throw std::runtime_error("JPEG encoding failed");
  }
  std::time_t now = std::time(nullptr);
  std::tm local{};
  char stamp[32];
  if (!localtime_r(&now, &local) ||
      !std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &local)) {
    throw std::runtime_error("Cannot timestamp photo");
  }

  // Use private, exclusive files even if multiple shots occur in the same second.
  const std::string pattern = directory + "/photo_" + stamp + "_XXXXXX.jpg";
  std::vector<char> path(pattern.begin(), pattern.end());
  path.push_back('\0');
  const int fd = ::mkstemps(path.data(), 4);
  if (fd < 0) throw std::runtime_error("Cannot create photo in " + directory);
  std::FILE* file = ::fdopen(fd, "wb");
  if (!file) {
    ::close(fd);
    ::unlink(path.data());
    throw std::runtime_error("Cannot open photo stream");
  }
  const auto count = std::fwrite(bytes.data(), 1, bytes.size(), file);
  if (std::fclose(file) != 0 || count != bytes.size()) {
    ::unlink(path.data());
    throw std::runtime_error("Cannot write complete photo");
  }
  return path.data();
}

// The timer runs independently of camera reads and OpenCV. It can only stop
// motion, never refresh a nonzero command from an earlier frame.
class Outputs {
 public:
  Outputs(ros::NodeHandle& nh, const Settings& s)
      : timeout_(s.control.frame_timeout_sec),
        command_(nh.advertise<geometry_msgs::Twist>(
            s.dry_run ? "cmd_vel_preview" : "/cmd_vel", 1)),
        state_(nh.advertise<std_msgs::String>("state", 1, true)),
        watchdog_(nh.createWallTimer(ros::WallDuration(0.02), &Outputs::check, this)) {
    ROS_INFO("Photo velocity output: %s", command_.getTopic().c_str());
    command_.publish(geometry_msgs::Twist());
  }

  ~Outputs() { command_.publish(geometry_msgs::Twist()); }

  void send(const photo::Decision& decision, photo::Phase phase, double frame_time) {
    std::lock_guard<std::mutex> guard(lock_);
    const double now = nowSec();
    frame_deadline_ = frame_time + timeout_;
    geometry_msgs::Twist message;
    if (now >= frame_deadline_) phase = photo::Phase::CameraFault;
    if (phase != photo::Phase::CameraFault && now < decision.motion_until && ros::ok()) {
      message.linear.x = decision.linear;
      message.angular.z = decision.angular;
      motion_deadline_ = decision.motion_until;
    } else {
      motion_deadline_ = 0.0;
    }
    command_.publish(message);
    report(phase, now);
  }

 private:
  void report(photo::Phase phase, double now) {
    if (phase != phase_ || now >= next_status_) {
      std_msgs::String status;
      status.data = photo::name(phase);
      state_.publish(status);
      phase_ = phase;
      next_status_ = now + 0.5;
    }
  }

  void check(const ros::WallTimerEvent&) {
    std::lock_guard<std::mutex> guard(lock_);
    const double now = nowSec();
    const bool expired = now >= frame_deadline_;
    if (motion_deadline_ != 0.0 && (expired || now >= motion_deadline_)) {
      command_.publish(geometry_msgs::Twist());
      motion_deadline_ = 0.0;
    }
    report(expired ? photo::Phase::CameraFault : phase_, now);
  }

  std::mutex lock_;
  double timeout_;
  double frame_deadline_ = 0.0;
  double motion_deadline_ = 0.0;
  double next_status_ = 0.0;
  photo::Phase phase_ = photo::Phase::CameraFault;
  ros::Publisher command_;
  ros::Publisher state_;
  ros::WallTimer watchdog_;
};

void openCamera(const Settings& s, cv::VideoCapture& cap) {
  if (!s.video_file.empty()) {
    if (!cap.open(s.video_file)) throw std::runtime_error("Cannot open video: " + s.video_file);
    ROS_INFO("Replaying %s at up to %d fps", s.video_file.c_str(), s.fps);
    return;
  }
  if (!cap.open(s.camera_device, cv::CAP_V4L2)) {
    throw std::runtime_error("Cannot open camera: " + s.camera_device);
  }
  cap.set(cv::CAP_PROP_BUFFERSIZE, 1);
  cap.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
  cap.set(cv::CAP_PROP_FRAME_WIDTH, s.width);
  cap.set(cv::CAP_PROP_FRAME_HEIGHT, s.height);
  cap.set(cv::CAP_PROP_FPS, s.fps);
  ROS_INFO("Opened %s (%gx%g)", s.camera_device.c_str(),
           cap.get(cv::CAP_PROP_FRAME_WIDTH), cap.get(cv::CAP_PROP_FRAME_HEIGHT));
}

void run(ros::NodeHandle& nh, const Settings& s) {
  // Keep CPU capacity for the ROS watchdog and serial transport on small boards.
  cv::setNumThreads(s.opencv_threads);
  photo::Controller control(s.control);
  photo::Detector detector(s.detection);
  detector.load(s.face_cascade, s.smile_cascade);
  makeDirectory(s.save_dir);

  cv::VideoCapture cap;
  Outputs outputs(nh, s);
  ros::AsyncSpinner spinner(1);
  openCamera(s, cap);
  spinner.start();
  ros::WallRate loop(s.fps);
  double next_log = 0;
  while (ros::ok()) {
    const double started = nowSec();
    cv::Mat frame;
    const bool valid = cap.read(frame) && !frame.empty();
    if (!ros::ok()) break;
    if (!valid && !s.video_file.empty()) {
      ROS_INFO("Video playback finished");
      break;
    }

    photo::Observation obs;
    if (valid && nowSec() - started < s.control.frame_timeout_sec) {
      if (s.rotate180) cv::rotate(frame, frame, cv::ROTATE_180);
      obs = detector.observe(frame, control.detection(started));
    }

    photo::Decision decision;
    const double now = nowSec();
    if (!valid) {
      control.cameraFault();
    } else {
      decision = control.update(now, obs, now - started);
    }
    if (control.phase() == photo::Phase::CameraFault) {
      detector.reset();
      ROS_WARN_THROTTLE(2.0, "Camera frame unavailable or stale; motion stopped");
    }
    outputs.send(decision, control.phase(), started);
    if (decision.capture) {
      const std::string path = savePhoto(s.save_dir, frame);
      ROS_INFO("CAPTURED: %s", path.c_str());
    }
    if (s.log_hz > 0.0 && now >= next_log) {
      ROS_INFO("STATE=%s hand=%d face=%d smile=%d area=%.3f center=(%.2f, %.2f)",
               photo::name(control.phase()), int(obs.hand), int(obs.face), int(obs.smile),
               obs.area, obs.x, obs.y);
      next_log = now + 1.0 / s.log_hz;
    }
    loop.sleep();
  }
}
}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "smile_photo_node");
  ros::NodeHandle nh("~");
  try {
    run(nh, readSettings(nh));
  } catch (const std::exception& e) {
    ROS_ERROR("Photo pipeline stopped: %s", e.what());
    return 1;
  }
  return 0;
}

