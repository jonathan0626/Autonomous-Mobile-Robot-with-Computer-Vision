#include <RobotDrive.h>
#include <RosDrive.h>

robot::RosDrive<0> drive;

void setup() {
  drive.begin(robot::photography);
}

void loop() {
  drive.spin();
}
