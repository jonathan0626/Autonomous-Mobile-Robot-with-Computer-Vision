# Verification

[Overview](../README.md) · [Hardware guide](bringup.md) · [CI workflow](../.github/workflows/ci.yml)

Run commands from the repository root. These checks use synthetic observations, generated blank frames and a host-side Arduino stub. They do not flash a board or measure real-world driving or recognition accuracy.

## Host tests

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
(cd build && ctest -C Release --output-on-failure)
python3 -m unittest discover -s tests/monitor
node tests/monitor/replay.test.js
node --test tests/monitor/demo.test.js
```

The C++ suite requires CMake 3.14+ and C++14. The monitor tests use standard Python 3 and Node.js 18+ libraries.

| Suite | What it checks |
| --- | --- |
| [Navigation](../tests/navigation) | Thresholds, glare rejection, bumper recovery, beacon lock, timeouts and stale input |
| [Photo controller](../tests/vision/photo_controller_test.cpp) | Gesture confirmation, framing, correction limits, cooldown and delayed frames |
| [Photo detector](../tests/vision/photo_detector_test.cpp) | Synthetic motion, invalid inputs and optional cascade loading, built when OpenCV is available |
| [Drive](../tests/firmware) | Production PID code with simulated pins, reverse transitions, command expiry, timer wrap and sensor sampling |
| [Monitor](../tests/monitor) | Snapshot expiry, loopback routes, replay controls and live values in a lightweight DOM stub |
| [Playground](../tests/monitor/demo.test.js) | Beacon tracking, replay timing and the same 300 ms sensor cutoff across forecast steps and animation frames |

With OpenCV 4 and `opencv-data` on Linux, also check that the real classifiers load.

```bash
models=/usr/share/opencv4/haarcascades
./build/photo_detector_test "$models/haarcascade_frontalface_default.xml" "$models/haarcascade_smile.xml"
```

## ROS integration

On Linux with the [ROS dependencies](bringup.md#build-the-ros-nodes) installed and loopback port 11384 free, run the following outside any active robot session.

```bash
bash tests/ros/check.sh
```

The script builds the catkin workspace, starts a temporary ROS master and closes it on exit. It launches both modes separately with dry run enabled.

1. Navigation receives synthetic light and IR messages. The test checks for a forward preview, drops both streams and checks for zero output even after publishing resumes.
2. Photography reads 100 generated blank frames through OpenCV. The live telemetry adapter must see a stationary preview while the controller waits for a hand. Playback must finish without saving a photo.
3. Both modes check that no publisher appears on `/cmd_vel`.

## Arduino Uno

The navigation sketch publishes light and IR data. The photo sketch runs only the drive. Both include [RobotDrive](../sketchbook/libraries/RobotDrive) and use the checked-in PID and rosserial libraries.

```bash
arduino-cli core update-index
arduino-cli core install arduino:avr@1.8.8
arduino-cli compile --fqbn arduino:avr:uno --libraries sketchbook/libraries sketchbook/light_receive_data
arduino-cli compile --fqbn arduino:avr:uno --libraries sketchbook/libraries sketchbook/smile_photo_node
```

Build sizes measured with Arduino CLI 1.6.1 and the core above, using the Uno target.

| Sketch | Flash | Static SRAM | SRAM remaining for stack and heap |
| --- | ---: | ---: | ---: |
| Navigation | 16,592 B | 1,406 B | 642 B |
| Photography | 14,902 B | 1,207 B | 841 B |

The serial buffers are sized for these specific messages. Recheck the largest incoming payload and outgoing negotiation packet if changing the topics or message types. Compile-time SRAM estimates exclude runtime stack usage.

## Reproduce the replay

[The trace generator](../tools/replay.cpp) feeds the production controllers scripted observations at 100 ms intervals. The photo scenario explicitly enables patrol and auto-adjustment with a shorter pause to exercise both behaviors. It bypasses image classification. The navigation scenario ends with a simulated disconnect.

After a host build on Linux, regenerate both the [monitor samples](../monitor/traces.js) and the [README graph](images/navigation.svg).

```bash
./build/rover_replay > monitor/traces.js
python3 tools/plot.py
git diff -- monitor/traces.js docs/images/navigation.svg
```

Review every changed transition before committing new traces. The monitor reads each sample as elapsed milliseconds, state, linear input, turn input, light ADC, IR low fraction and event label. Missing sensor values are `null`.
