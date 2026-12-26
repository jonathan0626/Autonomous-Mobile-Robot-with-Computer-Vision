# Build and run the rover

[Overview](../README.md) · [Verification](testing.md) · [Navigation settings](../catkin_ws/src/mobile_robot/config/navigation.yaml) · [Photography settings](../catkin_ws/src/mobile_robot/config/photo.yaml)

## Build the ROS nodes

Use a Linux ROS 1 environment with catkin, roscpp, geometry_msgs, std_msgs, roslaunch, OpenCV 4 development headers and the Haar models from `opencv-data`. The [CI workflow](../.github/workflows/ci.yml) lists the Debian Bookworm packages used for hardware-free tests. In an existing Noetic environment, source its setup file first.

```bash
cd catkin_ws
catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3
source devel/setup.bash
cd ..
```

The package builds without wiringPi. Physical navigation additionally needs wiringPi headers and the library at configure time. Reconfigure after installing them. Hardware mode requires `rosserial_python` and access to the serial device. The monitor uses Python 3 with `rospy`, `std_msgs` and `geometry_msgs` for live data.

## Preview a mode

Use one launch file at a time. Both default to `dry_run:=true`. The bridge stays off, navigation skips GPIO and the controller publishes only to its own preview velocity topic.

```bash
roslaunch mobile_robot light_receive_data.launch
```

Navigation waits for fresh light and IR data and a start request. For a complete simulation without hardware, run [the ROS checks](testing.md#ros-integration) on an isolated master.

```bash
roslaunch mobile_robot smile_photo.launch
```

Photography uses `/dev/video0` rotated 180° for the rover mount. **Preview still reads frames and saves photos** to `$HOME/photos` when triggered. Use `save_dir` to choose another directory. Each JPEG has a unique filename and owner-only access. Only capture people who have agreed to be photographed.

For a local, upright test clip, supply its absolute path and disable rotation. Playback requires dry run and exits at end of file.

```bash
roslaunch mobile_robot smile_photo.launch video_file:="$HOME/Videos/test.mp4" rotate180:=false
```

The default detector checks for motion in a skin-colored region. Lighting, skin tone and background affect its accuracy. The face and smile cascades load from the system OpenCV data directory. Set `face_cascade` and `smile_cascade` in [photo.yaml](../catkin_ws/src/mobile_robot/config/photo.yaml) for other installations. A single OpenCV worker is the default. Tune `opencv_threads` only after checking latency on the target board.

## Inspect telemetry

In a second terminal with ROS sourced, use one of these commands, then open [the loopback monitor](http://127.0.0.1:8000/).

```bash
python3 monitor/server.py --mode navigation
python3 monitor/server.py --mode photo
```

The default feed reads the selected preview topic. Add `--hardware` to observe the shared `/cmd_vel` stream. The bridge binds only to loopback, subscribes to ROS and serves static assets and `GET /api/snapshot`. It has no drive controls or camera endpoint. Expired readings become dashes. Live snapshots are sampled and may miss brief transitions.

The command plot leaves a gap after an invalid command, an expired command or **500 ms** without a snapshot. The bridge tracks command continuity as ROS messages arrive, so a fresh command cannot hide a timeout between browser polls. A recorded zero appears as **0.00** and missing data as **—**. The plot and event log reset on disconnect, bridge restart or a change of mode or topic.

| ROS topic | Message | Meaning |
| --- | --- | --- |
| `/light_data` | `std_msgs/Int16` | Trimmed ADC mean from A0, 0–1023. Lower means brighter. |
| `/ir_ratio` | `std_msgs/Float32` | Smoothed fraction of time the IR input was low, 0–1. |
| `/rpi_light_nav/state`, `/smile_photo_node/state` | `std_msgs/String` | Current controller state. |
| `/rpi_light_nav/cmd_vel_preview`, `/smile_photo_node/cmd_vel_preview` | `geometry_msgs/Twist` | Per-node preview commands. |
| `/cmd_vel` | `geometry_msgs/Twist` | Hardware commands. Only one publisher should own the drive. |

The existing firmware interprets `linear.x` and `angular.z` as **normalized inputs**. Left is `clamp(x − z, −1, 1)`, right is `clamp(x + z, −1, 1)`. Magnitude 1 requests 260 encoder A transitions per 100 ms. Measure wheel geometry and encoder resolution before connecting software that expects SI velocities.

## Hardware checklist

Use the [matching sketch](testing.md#arduino-uno) and a 115200 baud link. The default serial device is `/dev/ttyACM0`. Set `port` if it differs. Keep the wheels raised for initial checks and have a physical motor-power cutoff available. Confirm that no other node is publishing drive commands before enabling the bridge.

| Connection | Uno pins | Raspberry Pi BCM |
| --- | --- | --- |
| Left motor enable / direction / encoder A,B | D5 / D8,D9 / D2,D4 | — |
| Right motor enable / direction / encoder A,B | D6 / D10,D11 / D3,D7 | — |
| Light / IR receiver | A0 / D13 | — |
| Right / left bumper, active low | — | 17 / 27 |
| Select beacon search, active low | — | 23 |

Check external GPIO bias with `bump_pull: 0` or select the internal pull-ups with `1`. BCM 23 switches modes while armed. It **cannot stop the vehicle**. The camera mode does not read bumpers. Confirm encoder polarity, reverse behavior and stop latency at the bench. The new IR driver measures low time across the full 50 ms window. Recalibrate beacon thresholds with each physical transmitter.

### Navigation behavior

After bench checks, `roslaunch mobile_robot light_receive_data.launch dry_run:=false` connects the bridge. It starts disarmed. For interactive use with a running ROS master, start the bridge separately and launch the node directly in another terminal with a TTY.

```bash
rosrun rosserial_python serial_node.py _port:=/dev/ttyACM0 _baud:=115200
# In another ROS terminal, with the wheels raised
rosrun mobile_robot lightreceivedata _dry_run:=false
```

- Press **s** for profile 600 or **d** for 1500. Both sensor streams must be fresh and all switches released. Press **x** or **Space** to stop, **q** to exit. Launching without a TTY may prevent keyboard control. The optional `auto_start` launch argument arms once when ready and defaults to false.
- The initial forward interval lasts eight seconds. In cruise, two bright readings in the filtered 161–200 band trigger a hold. Six readings at or above 260 release it. A bumper cancels forward motion, then requests reverse for up to two seconds. A held bumper at the end latches a stop.
- BCM 23 selects beacon search. Profile 600 enters at 0.27–0.32 and retains lock at 0.24–0.35. Profile 1500 uses 0.38–0.48 and 0.37–0.50. Leaving the retention band stops forward motion immediately. After 1.2 s of loss the controller searches again. Search expires after 6.284 s.
- A sensor or control gap of 300 ms, a held bumper after recovery or an expired search requires a new start. Independently, the Uno disables motor PWM on a disconnected link or 500 ms without a valid command.

### Photography behavior

Four gesture frames enable face checks. The default shot requires a face occupying 2–35% of the frame, near the center, and eight consecutive smile detections. A two-second cooldown limits repeated captures.

Keep the default preview for stationary photography. Hardware mode uses `dry_run:=false` with the photography sketch. Patrol and framing motion each require a separate opt-in, `patrol_enable` or `auto_adjust_enable`. Test their preview commands first. A missing face cannot trigger a forward step. The frame watchdog stops motion on a stale frame, and the drive has its own command timeout.
