cmake_minimum_required(VERSION 3.10)
project(mobile_robot LANGUAGES CXX)

find_package(catkin REQUIRED COMPONENTS geometry_msgs roscpp std_msgs)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs objdetect videoio)
find_package(Threads REQUIRED)
catkin_package()

add_executable(lightreceivedata src/light_receive_data.cpp src/navigation.cpp)
add_executable(smile_photo_node src/smile_photo_node.cpp src/photo_controller.cpp src/photo_detector.cpp)
foreach(node lightreceivedata smile_photo_node)
  target_compile_features(${node} PRIVATE cxx_std_14)
  target_include_directories(${node} PRIVATE include ${catkin_INCLUDE_DIRS})
  target_link_libraries(${node} PRIVATE ${catkin_LIBRARIES})
  target_compile_options(${node} PRIVATE -Wall -Wextra)
endforeach()

target_include_directories(smile_photo_node SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(smile_photo_node PRIVATE ${OpenCV_LIBS} Threads::Threads)

find_path(WIRINGPI_INCLUDE_DIR wiringPi.h)
find_library(WIRINGPI_LIBRARY wiringPi)
if(WIRINGPI_INCLUDE_DIR AND WIRINGPI_LIBRARY)
  target_compile_definitions(lightreceivedata PRIVATE MOBILE_ROBOT_HAS_WIRINGPI=1)
  target_include_directories(lightreceivedata PRIVATE ${WIRINGPI_INCLUDE_DIR})
  target_link_libraries(lightreceivedata PRIVATE ${WIRINGPI_LIBRARY})
else()
  message(STATUS "wiringPi unavailable: navigation requires dry_run")
endif()

install(TARGETS lightreceivedata smile_photo_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
