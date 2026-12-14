# hg_sim

Home Guardian in Gazebo Harmonic. The robot model is `hg_description` with masses, collision
shapes and ros2_control added. The Teensy is replaced by `sim_teensy`, a node that runs the
firmware's own posture state machine, joint motion and crawl gait (`firmware/src`, compiled
unchanged) at 200 Hz on simulation time and drives the eight joints through a ros2_control
position controller. It uses the same topics as `teensy_bridge`, so the `servo` tool works
against the simulation.

**Status (December 2026): runs in Gazebo Harmonic on ROS 2 Jazzy (WSL2, Ubuntu 24.04).** The
robot stands up without falling (body at 192 mm: the 190 mm stand height plus the foot sphere
offset), walks forward at the commanded 0.04 m/s (0.40 m with 2 mm of sideways drift in
about 10 s of simulated time: 25 s of real time at a real-time factor of 0.40-0.44 with the
Gazebo window open), and in the threshold world steps onto the 30 mm strip and keeps walking
without falling. Not yet checked: turning, and body tilt on the threshold. The gait has no terrain
adaptation or IMU leveling yet, so a foot that lands on the strip tilts the body.

## What runs

| Part | Description |
| --- | --- |
| `worlds/flat.sdf`, `worlds/threshold.sdf` | Floor; the second adds a 30 mm x 40 mm door threshold 0.5 m ahead (test T-04 of the plan) |
| `urdf/hg_sim.urdf.xacro` | `hg_description` + ros2_control (position command per joint, start in the LIE pose), IMU, true body pose |
| `config/controllers.yaml` | `joint_state_broadcaster` and `leg_controller` (`position_controllers/JointGroupPositionController`) at 200 Hz |
| `sim_teensy` | The firmware's posture, joint motion and gait code; publishes `/leg_controller/commands` |
| `launch/sim.launch.py` | All of the above, `robot_state_publisher` and the Gazebo-ROS bridge |

Topics, in addition to those of `teensy_bridge` that `sim_teensy` provides (`/teensy/mode`,
`/teensy/faults`, `/teensy/connected`, `/teensy/command_result`, `/joint_targets`; it listens to
`/teensy/cmd_mode` and `/cmd_vel`):

| Topic | Type | Content |
| --- | --- | --- |
| `/joint_states` | `sensor_msgs/JointState` | Simulated joint angles (from `joint_state_broadcaster`) |
| `/imu/data` | `sensor_msgs/Imu` | Simulated IMU on `base_link`, 100 Hz |
| `/sim/odometry` | `nav_msgs/Odometry` | True body pose in `world`, 50 Hz: compare with what the gait commands |
| `/tf` | | `world` -> `base_link` (true pose) and the legs (`robot_state_publisher`) |
| `/clock` | `rosgraph_msgs/Clock` | Simulation time; every node runs with `use_sim_time` |

## Not simulated

- The servos and `joint_control.h`: torque rules, per-joint rate limits, servo faults,
  calibration. `servo calibrate`, `flip`, `angle`, `speed` and `restore` answer "not simulated".
- The serial link: `sim_teensy` is its own Teensy, so `HEARTBEAT_LOST` never happens.
- Going limp: `TORQUE_OFF` and `LIE` hold the last commanded angles.
- Sensors the gait does not use yet (foot switches, LiDAR, camera, thermal).

## Install (Ubuntu 24.04, or WSL2 on Windows)

Gazebo needs a desktop computer; it does not run on the robot's Pi. On Windows, use WSL2 with
Ubuntu 24.04 (`wsl --install -d Ubuntu-24.04` in PowerShell); its windows appear on the Windows
desktop.

1. ROS 2 Jazzy desktop, as in the
   [ROS 2 install guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
   (`ros-jazzy-desktop` and `ros-dev-tools`), then `sudo rosdep init && rosdep update`.
2. Gazebo Harmonic and ros2_control:

   ```bash
   sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers
   ```

   These are deliberately not in `package.xml`, so that `rosdep` on the Pi and in CI does not
   install Gazebo.
3. Clone the repository inside Linux (in WSL: in the Linux home folder, not under `/mnt/c`, which
   is slow and has Windows line endings), then build:

   ```bash
   cd home-guardian-robot-dog/ros2_ws
   source /opt/ros/jazzy/setup.bash
   rosdep install --from-paths src --ignore-src -y
   colcon build --symlink-install --packages-up-to hg_sim hg_teensy_bridge
   source install/setup.bash
   ```

## Run

```bash
ros2 launch hg_sim sim.launch.py                    # flat floor
ros2 launch hg_sim sim.launch.py world:=threshold   # 30 mm threshold 0.5 m ahead
ros2 launch hg_sim sim.launch.py gui:=false         # no Gazebo window
ros2 launch hg_sim sim.launch.py foxglove:=true     # foxglove_bridge on port 8765
```

The robot appears lying on its belly. In a second terminal (`source install/setup.bash`), use
the same commands as on the robot:

```bash
ros2 run hg_teensy_bridge servo stand        # stands up in 1.6 s
ros2 run hg_teensy_bridge servo walk 0.04    # crawls forward at 40 mm/s until Ctrl-C
ros2 run hg_teensy_bridge servo walk 0 0.2   # turns left on the spot
ros2 run hg_teensy_bridge servo stop         # feet back under the hips, then STAND
ros2 run hg_teensy_bridge servo lie
ros2 topic echo /sim/odometry --field pose.pose.position   # how far it really went
```

With `foxglove:=true`, the layout in `tools/foxglove/home_guardian.json` shows the model, and
plots the FL joint targets against the simulated angles. From Windows, connect Foxglove to
`ws://localhost:8765`.

## Tuning

- **Joint stiffness:** `position_proportional_gain` in `config/controllers.yaml`. Higher follows
  the gait more closely; too high shakes.
- **Joint strength:** the joint `effort` in `hg_description` (the STS3250's stall torque,
  4.9 N.m).
- **Masses:** in `hg_description/urdf/hg.urdf.xacro` (estimates, 2.55 kg in total). Replace them
  with weighed parts as the build progresses.
- **Friction:** the floor's `mu` in the world files (0.8).

## Troubleshooting

- **The Gazebo window is black or Gazebo crashes at start (often in WSL):** run
  `export LIBGL_ALWAYS_SOFTWARE=1` before the launch, or use `gui:=false`.
- **The robot stays limp or falls flat:** check that both controllers are active:
  `ros2 control list_controllers` should show `joint_state_broadcaster` and `leg_controller`
  as active.
- **`servo` says teensy_bridge is not running:** `sim_teensy` did not start; check the launch
  output.
