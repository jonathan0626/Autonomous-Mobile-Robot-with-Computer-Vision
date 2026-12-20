#pragma once

#include <stdint.h>

namespace robot {

struct Profile {
  float kp;
  uint8_t maxPwm;
  uint8_t reverseFloor;
};

constexpr Profile navigation = {0.6f, 250, 100};
constexpr Profile photography = {0.9f, 220, 90};
constexpr uint16_t sampleMs = 100;
constexpr uint16_t commandTimeoutMs = 500;

// One L298N and a pair of encoders are shared by both firmware modes.
void begin(Profile profile);
void command(float linear, float angular);
void update(bool connected);

}  // namespace robot
