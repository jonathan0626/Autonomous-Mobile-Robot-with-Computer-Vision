![Autonomous Rover — infrared beacon navigation and smile-triggered photos with ROS, OpenCV and Arduino](docs/cover.png)

<p align="center">
  <a href="https://jonathan0626.github.io/Autonomous-Mobile-Robot-with-Computer-Vision/"><img src="./docs/images/demo.svg" width="232" alt="Launch the interactive rover simulator"></a>
  <br>
  <sub>Drag the beacon, run the rover and interrupt its sensor feed.</sub>
</p>

<p align="center">
  <a href="#system-design"><strong>System design</strong></a> &nbsp;·&nbsp;
  <a href="docs/bringup.md">Hardware guide</a> &nbsp;·&nbsp;
  <a href="#build-and-verify">Build</a> &nbsp;·&nbsp;
  <a href="docs/testing.md">Tests</a>
</p>

## Try the replay

Select **Run rover** in the [playground](https://jonathan0626.github.io/Autonomous-Mobile-Robot-with-Computer-Vision/). Tap the map to move the beacon behind the rover. Watch the steering command change as the rover searches. Select **Cut sensor feed** to see how it stops.

The playground uses a simplified motion model. **Navigation** and **Photography** replay the C++ controllers’ responses to synthetic inputs. Positive steering turns left. The wheel targets follow the [Arduino mixer](sketchbook/libraries/RobotDrive/RobotDrive.cpp) and range from −1 to +1.

The scene illustrates commands between recorded timestamps, with small framing movements enlarged for clarity. It does not measure wheel travel or send commands to hardware.

<a href="https://jonathan0626.github.io/Autonomous-Mobile-Robot-with-Computer-Vision/">
  <picture>
    <source media="(max-width: 520px)" srcset="./docs/images/lab-mobile.webp">
    <img src="./docs/images/lab.webp" width="100%" alt="Rover Lab with a draggable infrared beacon, simulated field of view and drive commands">
  </picture>
</a>

At **19.2 s**, the navigation controller sets both speed and steering commands to zero, **300 ms** after the last sensor reading.

For offline playback, open [the local monitor](monitor/index.html) and press **Play**. To build the interactive site, run `python3 tools/build_demo.py` from the project root and serve `build/pages/` over HTTP. The static build excludes the ROS bridge.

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
