![Autonomous Rover — infrared beacon navigation and smile-triggered photos with ROS, OpenCV and Arduino](docs/cover.png)

<p align="center">
  <a href="#system-design"><strong>System design</strong></a> &nbsp;·&nbsp;
  <a href="docs/bringup.md">Hardware guide</a> &nbsp;·&nbsp;
  <a href="#build-and-verify">Build</a> &nbsp;·&nbsp;
  <a href="docs/testing.md">Tests</a>
</p>

## Try the replay

At **19.2 s**, the navigation controller sets both speed and steering commands to zero, **300 ms** after the last sensor reading.

Clone the repository, open [`monitor/index.html`](monitor/index.html) locally and press **Play**. The traces show how the rover’s C++ controllers respond to synthetic inputs. Playback runs offline without ROS or robot hardware.

![Controller output between 8.5 and 20.5 seconds. The rover holds, reverses, searches for a beacon, tracks it and stops on a sensor timeout.](docs/images/navigation.svg)

| Replay | What to watch for |
| --- | --- |
| [Navigation](catkin_ws/src/mobile_robot/src/navigation.cpp) | The rover backs away on contact and tracks the beacon. After a timeout, fresh readings alone cannot restart it. |
| [Photography](catkin_ws/src/mobile_robot/src/photo_controller.cpp) | After a hand gesture and a framing check, eight consecutive smiling frames trigger one capture at **6.2 s**. A two-second cooldown follows. |

## System design

A Raspberry Pi runs one ROS 1 controller at a time. Both modes send velocity commands to the same Arduino Uno, which uses encoder feedback to regulate each wheel independently.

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

Both launch files default to preview topics with the serial bridge off. In hardware mode the drive accepts normalized commands and disables PWM after **500 ms** without a fresh command.

| Layer | Implementation |
| --- | --- |
| Decisions | [Pure C++ controllers](catkin_ws/src/mobile_robot/include/mobile_robot) use timestamped observations. Unit tests run without ROS or GPIO. |
| Perception | [OpenCV detector](catkin_ws/src/mobile_robot/src/photo_detector.cpp) uses motion and skin-color heuristics for gestures, then Haar cascades for faces and smiles. |
| Hardware | [Shared Arduino drive](sketchbook/libraries/RobotDrive) handles direction, encoder feedback, PID and command expiry for both sketches. |
| Telemetry | [Local monitor](monitor) displays recorded controller output or subscribes to ROS through a read-only Python bridge. |

<details>
<summary><strong>Hardware photo</strong> · camera, front sensors and drive electronics</summary>

<p align="center">
  <img src="docs/images/rover.png" width="540" alt="The physical rover with its front sensors, camera and exposed control electronics">
</p>

</details>

## Build and verify

From the repository root with CMake 3.14+ and a C++14 compiler, run the host tests. OpenCV development files enable the additional detector test.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
cd build && ctest -C Release --output-on-failure
```

The [hardware guide](docs/bringup.md) covers ROS setup and launch. The [verification guide](docs/testing.md) covers firmware builds, integration tests and replay generation.

> [!IMPORTANT]
> This revision has been tested with simulated inputs and compiled for the Uno. Verify motor polarity, IR thresholds and stopping behavior on the physical rover before driving.

<sub>Shared for academic and portfolio demonstration purposes.</sub>
