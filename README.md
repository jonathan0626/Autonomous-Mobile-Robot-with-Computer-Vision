# Autonomous Mobile Robot

<img align="right" width="29%" src="docs/images/rover.png" alt="The differential-drive rover with its front sensors, camera and exposed control electronics">

**Light-guided navigation and smile-triggered photography on one differential-drive rover.**

A Raspberry Pi runs two C++ controllers. An Arduino Uno closes the speed loop at each wheel. A read-only monitor lets you follow the decisions that connect them.

**ROS 1** · **C++14** · **OpenCV** · **Arduino Uno**

[Try the replay](#try-the-replay)  ·  [System design](#system-design)  ·  [Hardware guide](docs/bringup.md)  ·  [Tests](docs/testing.md)

<br clear="right">

## Two modes, one drive

| Mode | Input | Behavior |
| --- | --- | --- |
| [Navigation](catkin_ws/src/mobile_robot/src/navigation.cpp) | Light level, IR duty cycle, bumpers | Hold at a bright target, back away on contact and track a selected beacon. Stop if either sensor stream goes stale. |
| [Photography](catkin_ws/src/mobile_robot/src/photo_controller.cpp) | Camera frames | Confirm a hand gesture, check face position and require eight consecutive smiling frames before saving a JPEG. |

## Try the replay

Open [`monitor/index.html`](monitor/index.html) **locally** after cloning. Press **Play** or jump to any event. The bundled traces use synthetic inputs and the same C++ controllers as the rover. No ROS installation, camera or network connection is needed.

![Controller output between 8.5 and 20.5 seconds. The rover holds, reverses, searches for a beacon, tracks it and stops on a sensor timeout.](docs/images/navigation.svg)

- **Navigation · 19.2 s** — Both commands drop to zero, 300 ms after the last sensor sample. Restoring data alone cannot restart the rover.
- **Photography · 6.2 s** — A simulated smile triggers one capture decision and a two-second cooldown. The replay never opens the camera.

## System design

```mermaid
flowchart LR
  A[Light + IR] --> N[Navigation]
  B[BCM switches] --> N
  C[Camera] --> V[OpenCV] --> P[Photo controller]
  N -->|Twist| S[rosserial]
  P -->|Twist| S
  S --> D[Uno · Wheel PID] --> M[Motors]
  M -->|Encoders| D
  N -.-> T[Read-only monitor]
  P -.-> T
```

Run **one mode at a time**. Both launch files default to preview topics and leave the serial bridge off. In hardware mode the drive accepts normalized commands and disables PWM after 500 ms without a fresh command.

| Layer | Implementation |
| --- | --- |
| Decisions | [Pure C++ controllers](catkin_ws/src/mobile_robot/include/mobile_robot) use timestamped observations. Unit tests run without ROS or GPIO. |
| Perception | [OpenCV detector](catkin_ws/src/mobile_robot/src/photo_detector.cpp) uses motion and skin-color heuristics for gestures, then Haar cascades for faces and smiles. |
| Hardware | [Shared Arduino drive](sketchbook/libraries/RobotDrive) handles direction, encoder feedback, PID and command expiry for both sketches. |
| Telemetry | [Local monitor](monitor) displays recorded controller output or subscribes to ROS through a read-only Python bridge. |

## Build and verify

From the repository root with CMake 3.14+ and a C++14 compiler, run the host tests. OpenCV development files enable the additional detector test.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
cd build && ctest -C Release --output-on-failure
```

For ROS, see [build and launch](docs/bringup.md). For firmware builds, integration tests and replay regeneration, see [verification](docs/testing.md).

> **Hardware status** — This revision has been tested with simulated inputs and compiled for the Uno. Verify motor polarity, IR thresholds and stopping behavior on the physical rover before driving.

<sub>Shared for academic and portfolio demonstration purposes.</sub>
