cmake_minimum_required(VERSION 3.14)
project(rover_host LANGUAGES CXX)

# Host-side checks share the production sources. ROS and GPIO are deliberately
# absent here. Use catkin_ws for the robot binaries.
enable_testing()
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(robot catkin_ws/src/mobile_robot)

add_library(controllers STATIC ${robot}/src/navigation.cpp ${robot}/src/photo_controller.cpp)
target_include_directories(controllers PUBLIC ${robot}/include)

function(controller_test name file)
  add_executable(${name} ${file})
  target_link_libraries(${name} PRIVATE controllers)
  add_test(NAME ${name} COMMAND ${name})
endfunction()

controller_test(navigation_test tests/navigation/navigation_test.cpp)
controller_test(photo_controller_test tests/vision/photo_controller_test.cpp)

add_executable(drive_test tests/firmware/test_robot_drive.cpp
  sketchbook/libraries/RobotDrive/RobotDrive.cpp sketchbook/libraries/PID/PID_v1.cpp)
target_compile_definitions(drive_test PRIVATE ARDUINO=10819)
target_include_directories(drive_test PRIVATE tests/firmware
  sketchbook/libraries/RobotDrive sketchbook/libraries/PID)
add_test(NAME drive_test COMMAND drive_test)

find_package(OpenCV QUIET COMPONENTS core imgproc objdetect)
if(OpenCV_FOUND)
  controller_test(photo_detector_test tests/vision/photo_detector_test.cpp)
  target_sources(photo_detector_test PRIVATE ${robot}/src/photo_detector.cpp)
  target_include_directories(photo_detector_test SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(photo_detector_test PRIVATE ${OpenCV_LIBS})
else()
  message(STATUS "Skipping photo_detector_test (OpenCV development files not found)")
endif()

add_executable(rover_replay tools/replay.cpp)
target_link_libraries(rover_replay PRIVATE controllers)
