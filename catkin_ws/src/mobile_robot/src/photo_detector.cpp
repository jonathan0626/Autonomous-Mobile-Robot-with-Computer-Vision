#include "mobile_robot/photo_detector.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace mobile_robot {
namespace photo {

Detector::Detector(const DetectorConfig& config) : cfg_(config) {
  if (!(cfg_.hand_area_min_ratio >= 0.0 &&
        cfg_.hand_area_min_ratio < cfg_.hand_area_max_ratio &&
        cfg_.hand_area_max_ratio <= 1.0 &&
        cfg_.hand_center_y_max_ratio > 0.0 && cfg_.hand_center_y_max_ratio <= 1.0 &&
        cfg_.motion_global_max_ratio > 0.0 && cfg_.motion_global_max_ratio <= 1.0) ||
      cfg_.motion_thresh < 0 || cfg_.motion_thresh > 255 || cfg_.motion_min_pixels < 0 ||
      !std::isfinite(cfg_.smile_scale) || cfg_.smile_scale <= 1.0 ||
      cfg_.smile_neighbors < 0) {
    throw std::invalid_argument("Invalid hand, motion or smile detection parameters");
  }
}

void Detector::load(const std::string& face_path, const std::string& smile_path) {
  if (!faces_.load(face_path)) {
    throw std::runtime_error("Cannot load face cascade: " + face_path);
  }
  if (!smiles_.load(smile_path)) {
    throw std::runtime_error("Cannot load smile cascade: " + smile_path);
  }
}

Observation Detector::observe(const cv::Mat& frame, Detection mode) {
  if (mode != Detection::Hand) reset();
  if (mode == Detection::None) return {};
  if (frame.cols < 2 || frame.rows < 2 || frame.type() != CV_8UC3) {
    reset();
    throw std::invalid_argument("Expected a non-empty BGR camera frame");
  }

  cv::Mat small, gray;
  cv::resize(frame, small, cv::Size(), 0.5, 0.5, cv::INTER_LINEAR);
  cv::cvtColor(small, gray, cv::COLOR_BGR2GRAY);
  cv::equalizeHist(gray, gray);
  if (mode == Detection::Hand) {
    Observation out;
    out.hand = hand(small, gray);
    return out;
  }
  return face(gray, mode == Detection::Face);
}

bool Detector::hand(const cv::Mat& small, const cv::Mat& gray) {
  cv::Mat blurred;
  cv::GaussianBlur(gray, blurred, cv::Size(7, 7), 0);
  if (previous_.size() != blurred.size()) {
    previous_ = blurred;
    return false;
  }

  cv::Mat motion;
  cv::absdiff(blurred, previous_, motion);
  previous_ = blurred;
  cv::threshold(motion, motion, cfg_.motion_thresh, 255, cv::THRESH_BINARY);
  cv::dilate(motion, motion, cv::Mat());
  const double pixels = static_cast<double>(gray.total());
  const int moving = cv::countNonZero(motion);
  if (moving < cfg_.motion_min_pixels || moving > cfg_.motion_global_max_ratio * pixels) {
    return false;
  }

  // A moving skin-colored region is a heuristic, not a hand classifier.
  cv::Mat ycrcb, skin;
  cv::cvtColor(small, ycrcb, cv::COLOR_BGR2YCrCb);
  cv::inRange(ycrcb, cv::Scalar(0, 133, 77), cv::Scalar(255, 173, 127), skin);
  cv::erode(skin, skin, cv::Mat());
  cv::dilate(skin, skin, cv::Mat(), cv::Point(-1, -1), 2);
  cv::bitwise_and(skin, motion, skin);

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(skin, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
  double largest = 0.0;
  cv::Rect box;
  for (const auto& contour : contours) {
    const double area = cv::contourArea(contour);
    if (area > largest) {
      largest = area;
      box = cv::boundingRect(contour);
    }
  }
  const double ratio = largest / pixels;
  const double center_y = (box.y + 0.5 * box.height) / gray.rows;
  return largest > 0.0 && ratio >= cfg_.hand_area_min_ratio &&
      ratio <= cfg_.hand_area_max_ratio && center_y <= cfg_.hand_center_y_max_ratio;
}

Observation Detector::face(const cv::Mat& gray, bool detect_smile) {
  if (faces_.empty() || smiles_.empty()) {
    throw std::logic_error("Load both cascade models before detecting faces");
  }
  std::vector<cv::Rect> faces;
  faces_.detectMultiScale(gray, faces, 1.1, 4, 0, cv::Size(40, 40));
  if (faces.empty()) return {};
  const auto& box = *std::max_element(faces.begin(), faces.end(),
      [](const cv::Rect& a, const cv::Rect& b) { return a.area() < b.area(); });

  Observation out;
  out.face = true;
  out.area = box.area() / static_cast<double>(gray.total());
  out.x = (box.x + 0.5 * box.width) / gray.cols;
  out.y = (box.y + 0.5 * box.height) / gray.rows;
  if (detect_smile) {
    std::vector<cv::Rect> smiles;
    smiles_.detectMultiScale(gray(box), smiles, cfg_.smile_scale,
                             cfg_.smile_neighbors, 0, cv::Size(15, 15));
    out.smile = !smiles.empty();
  }
  return out;
}

}  // namespace photo
}  // namespace mobile_robot
