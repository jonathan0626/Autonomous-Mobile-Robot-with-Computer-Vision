#pragma once

#include <ros.h>
#include <geometry_msgs/Twist.h>
#include "RobotDrive.h"

namespace robot {

template <uint8_t publisherCount>
class RosDrive {
  // rosserial declares a fixed C array, so keep one slot in subscriber-only mode.
  static constexpr int publisherSlots = publisherCount ? publisherCount : 1;

  // RX holds a payload (Twist = 6 float64s = 48 bytes). TX must also fit
  // negotiation: 8 frame + 18 TopicInfo fields + 32 MD5 + topic/type.
  // /cmd_vel + geometry_msgs/Twist needs 85 bytes, both sensor topics need 82.
  static constexpr int rxBytes = 96;
  static constexpr int txBytes = 128;

 public:
  ros::NodeHandle_<ArduinoHardware, 1, publisherSlots, rxBytes, txBytes> node;

  void begin(Profile profile) {
    robot::begin(profile);
    node.getHardware()->setBaud(115200);
    node.initNode();
    node.setSpinTimeout(5);
    node.subscribe(velocity_);
  }

  void spin() {
    node.spinOnce();
    robot::update(node.connected());
  }

 private:
  static void velocity(const geometry_msgs::Twist& msg) {
    robot::command(msg.linear.x, msg.angular.z);
  }

  ros::Subscriber<geometry_msgs::Twist> velocity_{"/cmd_vel", velocity};
};

}  // namespace robot
