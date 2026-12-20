#pragma once

#include <string>

#include <opencv2/core.hpp>
#include <opencv2/objdetect.hpp>

#include "mobile_robot/photo_controller.hpp"

namespace mobile_robot {
namespace photo {

struct DetectorConfig {
  double hand_area_min_ratio = 0.0065;
  double hand_area_max_ratio = 0.20;
  double hand_center_y_max_ratio = 0.85;
  int motion_thresh = 18;
  int motion_min_pixels = 1200;
  double motion_global_max_ratio = 0.30;
  double smile_scale = 1.10;
  int smile_neighbors = 25;
};

class Detector {
 public:
  explicit Detector(const DetectorConfig& config);
  void load(const std::string& face_path, const std::string& smile_path);
  // Input is an upright BGR frame. None resets the motion reference.
  Observation observe(const cv::Mat& frame, Detection mode);
  void reset() { previous_.release(); }

 private:
  bool hand(const cv::Mat& small, const cv::Mat& gray);
  Observation face(const cv::Mat& gray, bool detect_smile);

  DetectorConfig cfg_;
  cv::CascadeClassifier faces_;
  cv::CascadeClassifier smiles_;
  cv::Mat previous_;
};

}  // namespace photo
}  // namespace mobile_robot
