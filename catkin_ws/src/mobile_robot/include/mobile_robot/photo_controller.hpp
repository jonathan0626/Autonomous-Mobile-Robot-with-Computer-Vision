#pragma once

namespace mobile_robot {
namespace photo {

// Times are monotonic seconds. Speeds are forwarded unchanged to /cmd_vel.
struct Config {
  bool require_hand = true;
  int hand_frames_required = 4;
  int smile_frames_required = 8;
  double face_area_min_ratio = 0.02;
  double face_area_max_ratio = 0.35;
  double face_center_margin = 0.18;
  double cooldown_sec = 2.0;
  double frame_timeout_sec = 0.5;

  bool patrol_enable = false;
  double turn_speed = 0.35;
  double turn_duration = 0.30;
  double pause_duration = 2.70;
  int sweep_steps = 8;
  double pause_settle_sec = 0.5;

  bool auto_adjust_enable = false;
  double approach_speed = 0.07;
  double approach_step_sec = 0.25;
  double approach_settle_sec = 0.45;
  int framed_bad_frames_to_step = 12;
  int approach_max_steps = 20;
  bool align_enable = false;
  double align_ang_speed = 0.25;
  double align_step_sec = 0.18;
  bool retreat_enable = false;
  double retreat_speed = 0.06;
  bool abort_on_fail = true;
  int abort_no_person_frames = 300;

  void validate() const;
};

struct Observation {
  bool hand = false;
  bool face = false;
  bool smile = false;
  // Face area and center normalized by the image area and dimensions.
  double area = 0.0;
  double x = 0.5;
  double y = 0.5;
};

struct Decision {
  double linear = 0.0;
  double angular = 0.0;
  bool capture = false;
  double motion_until = 0.0;
};

enum class Phase { Waiting, Turning, Framing, Adjusting, Settling, Cooldown, CameraFault };
enum class Detection { None, Hand, Face, Position };
const char* name(Phase phase);

class Controller {
 public:
  explicit Controller(const Config& config);
  Phase phase() const { return phase_; }
  Detection detection(double now) const;
  // Include capture and inference latency in the frame freshness check.
  Decision update(double now, const Observation& observation, double frame_age = 0.0);
  void cameraFault();

 private:
  enum class Action { Stop, Forward, Reverse, Left, Right };
  void wait(double now);
  void frame();
  Decision patrol(double now, bool hand);
  Decision adjust(double now, const Observation& obs);
  Action correction(const Observation& obs) const;
  Decision motion() const;

  Config cfg_;
  Phase phase_ = Phase::CameraFault;
  double last_update_ = 0.0;
  double last_frame_ = 0.0;
  double cooldown_until_ = 0.0;
  double deadline_ = 0.0;
  double hand_ready_ = 0.0;
  int sweep_count_ = 0;
  int turn_dir_ = 1;
  int hands_ = 0;
  int smiles_ = 0;
  int missing_ = 0;
  int steps_ = 0;
  int corrections_ = 0;
  Action action_ = Action::Stop;
};

}  // namespace photo
}  // namespace mobile_robot
