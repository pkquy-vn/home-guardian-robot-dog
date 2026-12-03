# hg_teensy_bridge

ROS 2 node `teensy_bridge`: owns the serial link to the Teensy 4.1. It sends HEARTBEAT, MODE,
CLEAR_FAULT and the servo commands, and publishes what the Teensy reports. The `servo`
command-line tool calibrates and tests joints through the bridge. Protocol details are in
[docs/protocol.md](../../../docs/protocol.md); servo motion and safety in
[docs/servo-motion.md](../../../docs/servo-motion.md).

The heartbeat is sent from a timer on the node's executor, never from a separate thread. If the
node stalls or stops, heartbeats stop and the Teensy raises `HEARTBEAT_LOST` within 500 ms. If the
serial port is missing or disappears (USB re-enumeration, reflash), the node logs it once,
retries every second and recovers on its own.

Only one bridge can run. The port is opened with an exclusive lock; if the port exists but
another program holds it (a second bridge, for example `robot.launch.py` started twice), the
node logs an error and exits with a non-zero code. Find the other one with
`pgrep -af teensy_bridge`. When the bridge exits with an error, the launch that started it
(`bridge.launch.py` or `robot.launch.py`) stops all its other nodes too.

## Run

```bash
ros2 launch hg_bringup robot.launch.py        # bridge + robot_state_publisher
ros2 launch hg_teensy_bridge bridge.launch.py # bridge only
```

## Parameters

| Name | Default | Description |
| --- | --- | --- |
| `port` | `/dev/ttyACM0` | Serial port of the Teensy |
| `baud` | `115200` | Baud rate (ignored by USB serial) |
| `heartbeat_rate_hz` | `20.0` | HEARTBEAT send rate |
| `status_timeout_s` | `0.5` | The link counts as connected while STATUS arrived within this time |
| `calibration_file` | `~/.config/home_guardian/servo_calibration.yaml` | The Pi's copy of the joint calibration. Empty: keep no copy |

All five are also launch arguments. With `ros2 run`, give the float parameters a decimal point,
for example `-p heartbeat_rate_hz:=20.0`.

## Interfaces

| Name | Type | Description |
| --- | --- | --- |
| `/teensy/mode` (pub) | `std_msgs/UInt8` | STATUS mode, about 10 Hz |
| `/teensy/faults` (pub) | `std_msgs/UInt16` | STATUS fault bits (bit 0 `HEARTBEAT_LOST`) |
| `/teensy/connected` (pub) | `std_msgs/Bool` | Link state; 2 Hz and on change |
| `/joint_states` (pub) | `sensor_msgs/JointState` | Joint angles in radians, 50 Hz, names `fl_hip_joint` … `rr_knee_joint`. Measured for joints whose servo is present and calibrated, commanded otherwise |
| `/diagnostics` (pub) | `diagnostic_msgs/DiagnosticArray` | 1 Hz. Teensy link: state, STATUS rate, mode, faults and their causes, speed limit, CRC errors, heartbeats. One status per servo, see below |
| `/teensy/command_result` (pub) | `std_msgs/String` | The Teensy's answer to every command, as `OK: ...` or `FAILED: ...` |
| `/joint_targets` (pub) | `sensor_msgs/JointState` | The angle every joint is driven to (posture, gait or test target), 50 Hz |
| `/tf` (pub) | `world` → `base_link` | Where the firmware puts the body: commanded motion, not a measurement. See [docs/gait.md](../../../docs/gait.md) |
| `/teensy/cmd_mode` (sub) | `std_msgs/UInt8` | Requested mode, sent as MODE |
| `/cmd_vel` (sub) | `geometry_msgs/Twist` | Body velocity for WALK: `linear.x` in m/s, `angular.z` in rad/s. The latest message is sent to the Teensy every 50 ms for 0.25 s; the Teensy clamps it and stops the gait 0.5 s after the last one it got |
| `/teensy/servo_command` (sub) | `hg_msgs/ServoCommand` | Calibration and joint test commands, published by the `servo` tool |
| `/teensy/clear_fault` (srv) | `std_srvs/Trigger` | Sends CLEAR_FAULT. Success means sent: the answer is on `/teensy/command_result` |

The bridge also logs every answer, and the cause of every servo fault.

## The `servo` tool

```bash
ros2 run hg_teensy_bridge servo show                  # calibration and state of every joint
ros2 run hg_teensy_bridge servo lie                   # postures: lie, sit, stand
ros2 run hg_teensy_bridge servo calibrate fl_hip fl_knee
ros2 run hg_teensy_bridge servo flip fl_knee          # invert the direction sign
ros2 run hg_teensy_bridge servo angle fl_knee 100     # drive one joint, in degrees
ros2 run hg_teensy_bridge servo speed 30              # speed limit, in deg/s
ros2 run hg_teensy_bridge servo clear-fault
ros2 run hg_teensy_bridge servo restore               # send the Pi's calibration copy back
ros2 run hg_teensy_bridge servo off                   # torque off, now
ros2 run hg_teensy_bridge servo walk 0.04             # walk until Ctrl-C: vx in m/s, [wz in rad/s]
ros2 run hg_teensy_bridge servo stop                  # zero velocity, then back to STAND
```

`lie`, `sit` and `stand` send one mode request and wait for the answer. A refusal is printed
with its reason and the next command to run, for example
`refused: mode is TORQUE_OFF; run 'servo lie' first`, and the exit code is non-zero. `show`
warns when it sees more than one `teensy_bridge` node.

The procedure and the safety rules are in
[docs/servo-motion.md](../../../docs/servo-motion.md); the gait in
[docs/gait.md](../../../docs/gait.md).

**Calibration copy:** the Teensy stores the calibration. The bridge mirrors it into
`calibration_file`, which is outside the repository, whenever it changes. A joint the Teensy
reports as uncalibrated keeps its saved entry; `servo restore` sends the saved entries back.

## Servo diagnostics

`/diagnostics` carries one status per servo, named by joint: `servo 1 FL hip` to
`servo 8 RR knee`. Servo values: `present`, `position_raw`, `position_deg` (the servo's own
angle), `speed_raw`, `load_percent`, `current_ma`, `current_raw`, `voltage_v`, `temperature_c`,
`status` and `status_bits`. Joint values: `calibrated`, `direction`, `reference_raw`, `torque`
(as the servo reports it), `driven`, `test_target`, `target_deg`, `measured_deg` and
`drive_block` (why the joint cannot be given torque, or `none`). Bus health since the Teensy
booted: `read_errors` (reads without a reply), `rejected_replies` (replies that were not the
answer, or readings with an impossible temperature), `last_rejected_temp_c`,
`reply_time_max_us`, and `voltage_min_v` (lowest supply voltage the servo has reported). The
node logs when a counter goes up; `servo show` lists the counters. They should stay at 0.

| Level | When |
| --- | --- |
| OK | Present and normal |
| WARN | 60 deg C or above, or a status bit is set |
| ERROR | Missing, or 70 deg C or above |
| STALE | No SERVO_STATE from the Teensy for 1 s |

The node also logs one summary when the servo states are first known, then one line whenever a
servo appears or goes missing.

## Examples

Request STAND:

```bash
ros2 run hg_teensy_bridge servo stand
```

Clear a latched fault:

```bash
ros2 run hg_teensy_bridge servo clear-fault
```

Watch the Teensy's answers:

```bash
ros2 topic echo /teensy/command_result
```
