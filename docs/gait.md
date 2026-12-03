# Crawl gait and the live model

WALK mode: a static crawl driven by a body velocity. Implemented in `firmware/src/gait.h`
(plain C++, the same code runs on the Teensy and in the host check
`firmware/test_host/test_gait.cpp`). Being tested on one leg in the air; it has not walked on
the ground yet.

## Gait

| Parameter | Value |
| --- | --- |
| Swing order | RL, FL, RR, FR: one leg at a time, each in its own quarter of the cycle |
| Cycle time T | 2.0 s, shortened down to 1.6 s for long steps (settable 1.6 to 3.0 s in the code) |
| Duty | 0.80: a swing takes 0.2 T (0.4 s at T = 2.0 s) |
| Step | at most 80 mm over the ground per cycle; yaw at most 0.4 rad per cycle |
| Swing height | 45 mm (control points); the foot's highest point is 39 mm |
| Body shift | 15 mm along x away from the swinging leg, 3 deg roll raising its side |
| Command limits | vx 0.08 m/s forward, 0.05 m/s back; wz 0.25 rad/s |

- **Step length.** A leg's step over the ground is `T * (vx - wz * y)`, with y = +95 mm on the
  left and -95 mm on the right: the legs only move in their own plane, so turning is done with
  different step lengths. If a step would be longer than 80 mm, T is shortened to 1.6 s and
  then the velocity is scaled down. The fastest forward speed is therefore 0.05 m/s.
- **Stance.** The foot moves back under the hip at the speed of the body at that leg, so it
  stays planted and the ground speed equals the commanded speed. (Over a stance the foot
  travels 0.8 of the step length under the hip.) A foot on the ground never goes further than
  40 mm from its default position: the body waits instead. That happens in the first cycle
  after a start and after a reversal.
- **Swing.** A Bezier curve with five control points: lift-off, 10 mm behind lift-off at 45 mm,
  the midpoint at 45 mm, 10 mm beyond touchdown at 45 mm, touchdown. The foot lands on the
  nominal ground plane. The curve parameter is eased, so the foot leaves and meets the ground
  at 30 % of the uniform speed: with a uniform parameter the knee would need 377 deg/s at
  T = 2.0 s. As built, the fastest joint (the knee) needs 229 deg/s at T = 2.0 s and 285 deg/s
  at T = 1.6 s; the hip needs up to 252 deg/s.
- **Body shift.** Over the 0.15 s before a lift-off the body moves 15 mm along x away from that
  leg and rolls 3 deg to raise its side; the shift is taken back over the 0.15 s after
  touchdown; the roll is held through both swings of one side. The time between two swings is
  shorter than 0.15 s (0.1 s at T = 2.0 s), so the shift for the next leg starts while the
  previous foot is still coming down.
- **Start and stop.** The first non-zero velocity starts a cycle. With a zero velocity every
  leg steps back to its default position at its turn (about one cycle), and the gait is then
  idle in the STAND pose.

Not included: IMU leveling, foot switches, terrain adaptation, leg odometry.

## Mode and safety

- WALK is entered from STAND (1.0 s). It is refused while a servo that answers cannot be driven.
- The velocity comes in CMD_VEL (`/cmd_vel`). It is clamped on the Teensy, and a command older
  than 0.5 s counts as zero. While `/cmd_vel` messages keep arriving, the bridge sends the
  latest one to the Teensy every 50 ms; it stops 0.25 s after the last message.
- Leaving WALK (STAND request) is accepted at once and carried out when the gait is idle: the
  swing in progress is finished and every foot is back at its default position. TORQUE_OFF,
  a heartbeat loss and servo faults act immediately, as in every other mode.
- While the gait runs, a joint follows it at up to 300 deg/s instead of the posture speed limit.
  A joint only gets the higher limit after it has reached its target at the posture speed limit.
  Joint tests (`servo angle`) are refused in WALK.
- All torque rules and servo faults of [servo-motion.md](servo-motion.md) stay in force.

```bash
ros2 run hg_teensy_bridge servo walk 0.04        # vx in m/s; goes to STAND and WALK first
ros2 run hg_teensy_bridge servo walk 0.03 0.1    # with a yaw rate in rad/s
ros2 run hg_teensy_bridge servo stop             # zero velocity, then back to STAND
```

`walk` publishes `/cmd_vel` at 10 Hz until Ctrl-C. On Ctrl-C it sends a zero velocity: the feet
return to their default positions and the mode stays WALK.

## Live model (digital twin)

The model shows what the firmware commands and, for joints with a calibrated servo, what is
measured:

- `/joint_states` (50 Hz): all eight URDF joints. Measured angles for joints whose servo is
  present and calibrated; posture or gait targets for the others.
- `/joint_targets` (50 Hz): the target of every joint, for plotting against `/joint_states`.
- `world -> base_link` (50 Hz): where the firmware puts the body. Position and yaw are the
  commanded velocity integrated since boot; height, roll and the body shift come from the gait;
  in the postures, height and pitch are those at which the feet are on the ground. It is not a
  measurement. Walking straight, the feet on the ground stay in place; in a turn they slide
  sideways a little, as they will on the real robot (the legs cannot move sideways).

The URDF joint values are the firmware angles in radians, with no conversion:
`firmware/test_host/check_twin.py` compares the firmware's foot positions with the URDF chain
(LIE, SIT, STAND and two mid-swing poses) and the joint limits.

### Foxglove

On the Pi, once: `sudo apt install ros-jazzy-foxglove-bridge`. `robot.launch.py` then starts
`foxglove_bridge` on port 8765 (`foxglove:=false` leaves it out).

In Foxglove (desktop or web): **Open connection**, **Foxglove WebSocket**, `ws://<pi-ip>:8765`.
Then **Layout menu, Import from file...** and choose
[`tools/foxglove/home_guardian.json`](../tools/foxglove/home_guardian.json). The model is made
of boxes and cylinders, so there are no mesh files to load.

The plot paths use Foxglove's `@degrees` function (radians to degrees). The layout file has not
been import-tested. If it does not load, or a panel stays empty, set the two panels up by hand:

1. Add a **3D** panel. In its settings, under **Frame**: **Display frame** `base_link` and
   **Follow mode** **Position**. Under **Topics**, make `/robot_description` visible. Under
   **Custom layers**, add a **Grid** and set its **Frame** to `world`, **Size** 4 and
   **Divisions** 40.
2. Add a **Plot** panel with four series: `/joint_targets.position[0].@degrees`,
   `/joint_states.position[0].@degrees` (FL hip), `/joint_targets.position[1].@degrees` and
   `/joint_states.position[1].@degrees` (FL knee). If a series shows an error, remove
   `.@degrees` (the values are then in radians).
