#include "mobile_robot/photo_detector.hpp"

#include <cstdlib>
#include <iostream>
#include <stdexcept>

using namespace mobile_robot::photo;

namespace {
void check(bool pass, const char* description) {
  if (!pass) {
    std::cerr << "FAILED: " << description << '\n';
    std::exit(EXIT_FAILURE);
  }
}
}  // namespace

int main(int argc, char** argv) {
  Detector detector(DetectorConfig{});
  const cv::Mat background = cv::Mat::zeros(480, 640, CV_8UC3);
  const cv::Scalar skin(80, 135, 200);
  cv::Mat moving = background.clone();
  moving(cv::Rect(200, 120, 160, 120)).setTo(skin);

  check(!detector.observe(background, Detection::Hand).hand, "baseline only");
  check(detector.observe(moving, Detection::Hand).hand, "localized moving region");
  check(!detector.observe(moving, Detection::Hand).hand, "stationary region");
  check(!detector.observe(cv::Mat(480, 640, CV_8UC3, skin), Detection::Hand).hand,
        "reject global motion");
  detector.observe(background, Detection::None);
  check(!detector.observe(moving, Detection::Hand).hand, "discard pre-turn baseline");
  check(!detector.observe(cv::Mat::zeros(240, 320, CV_8UC3), Detection::Hand).hand,
        "reinitialize on size change");
  try {
    detector.observe(cv::Mat(), Detection::Hand);
    check(false, "empty input must not activate hand");
  } catch (const std::invalid_argument&) {}

  if (argc == 3) {
    detector.load(argv[1], argv[2]);
    check(!detector.observe(background, Detection::Face).face, "no face on a blank frame");
    check(!detector.observe(background, Detection::Position).face, "no tracking target");
  } else if (argc != 1) {
    std::cerr << "Usage: photo_detector_test [FACE_XML SMILE_XML]\n";
    return EXIT_FAILURE;
  }
  std::cout << "Photo detector checks passed\n";
}
