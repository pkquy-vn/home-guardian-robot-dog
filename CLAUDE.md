# CLAUDE.md

Guidance for Claude Code (and anyone else) working in this repository.

## Project context

Home Guardian is a custom 8-DOF quadruped robot for autonomous indoor patrol.

- **Raspberry Pi 5 (8 GB):** Ubuntu Server 24.04, ROS 2 Jazzy. High-level software.
  `ros2_ws/src`: `hg_teensy_bridge` (ament_python, owns the serial link), `hg_description`
  (xacro URDF), `hg_bringup` (launch), `hg_perception` (MLX90640 thermal camera driver in C++ with
  the Melexis API vendored unchanged in `third_party/`; Python person and fire detector and
  false-color snapshot tool), `hg_msgs` (custom messages), `hg_sim` (Gazebo Harmonic: worlds,
  ros2_control model, and `sim_teensy`, which compiles the firmware's posture, joint motion and
  gait sources unchanged and stands in for the bridge and the Teensy; Gazebo packages are
  deliberately not in its `package.xml`). The other `hg_*` packages are planned but not written
  yet.
- **Teensy 4.1:** bare-metal Arduino-framework firmware built with PlatformIO
  (`firmware/`). Real-time controller. Connected to the Pi over USB as `/dev/ttyACM0`.
- **Link:** framed binary serial protocol, `0xA5 | type | length | payload | CRC-16/CCITT-FALSE`
  (little-endian). Defined in `common/include/protocol.h`; the single Python mirror is
  `ros2_ws/src/hg_teensy_bridge/hg_teensy_bridge/protocol.py`, used by the bridge node and
  `tools/test_link.py`. USB serial for now; hardware UART deferred
  (`docs/decisions/0001-usb-serial-link.md`).
- Implemented message types: HEARTBEAT, CMD_VEL, MODE, CLEAR_FAULT, CALIBRATION, JOINT_TARGET,
  SPEED_LIMIT (Pi → Teensy), STATUS, JOINT_STATE, SERVO_STATE, JOINT_STATUS, FAULT, ACK,
  BODY_STATE and SERVO_STATS (Teensy → Pi). All other IDs are reserved without a payload
  definition.
- Firmware safety logic: posture mode state machine and latching heartbeat watchdog in
  `firmware/src/posture.h` (plain C++, host-tested). See
  `docs/decisions/0002-heartbeat-loss-latches.md`.
- Kinematics (high risk, host-tested): leg IK/FK and reference poses in
  `firmware/src/kinematics.h`; conventions, poses and the URDF mapping in `docs/kinematics.md`.
  The knees are behind the hips on all four legs (one constant, `kKneeSide`; hip limits -100 to
  +45 deg). Keep `hg_description` consistent with it. Its masses and collision shapes are
  estimates for `hg_sim`; the body's mass is on `base_inertia` (KDL rejects a root inertia).
- Servo bus (high risk): Feetech STS3250 servos, IDs 1-8, on Teensy `Serial1` half-duplex
  (`firmware/src/servo_*.h`, `docs/servo-bus.md`).
- Servo motion (high risk, not host-tested): torque rules, rate-limited motion and servo faults
  in `firmware/src/joint_control.h`; joint calibration (Teensy EEPROM) in
  `firmware/src/calibration.h`. See `docs/servo-motion.md` and
  `docs/decisions/0003-joint-calibration-in-teensy-eeprom.md`. Pi side: the `servo` tool in
  `hg_teensy_bridge`. Being tested on one leg (FL: servo IDs 1 and 2).
- Gait (high risk, host-checked): static crawl for WALK in `firmware/src/gait.h`, driven by
  `/cmd_vel`; see `docs/gait.md`. `firmware/test_host/test_gait.cpp` checks reach, joint limits
  and joint speed; `check_twin.py` checks the URDF against the firmware kinematics. The live
  model (Foxglove) gets `world -> base_link` from the firmware's BODY_STATE: commanded, not
  measured.
- **The repository is public.**

## Build and test

Run from the repository root.

```bash
python3 common/test/test_protocol.py        # host protocol test: g++ vs Python, no hardware
firmware/test_host/run_tests.sh             # host tests: posture, kinematics, gait, servo
                                            # reply path and safety filter, URDF twin
                                            # (the twin check needs: pip install xacro, or ROS)
pio run -d firmware                         # build the firmware
clang-format --dry-run --Werror common/include/*.h common/test/*.cpp firmware/src/*.cpp
```

Need the hardware and the owner's permission:

```bash
pio run -d firmware -t upload               # upload firmware: ASK FIRST
python3 tools/test_link.py /dev/ttyACM0     # live link test against the Teensy
```

ROS 2: `source /opt/ros/jazzy/setup.bash`, then `colcon build --symlink-install` in `ros2_ws/`.

CI runs on every push and pull request: `firmware.yml` (host tests, `pio run`) and
`ros2.yml` (`colcon build` in the `ros:jazzy-ros-base` container).

## Conventions

- **Commits:** Conventional Commits (`feat`, `fix`, `docs`, `test`, `ci`, `chore`, `refactor`),
  with a scope where it helps: `firmware`, `protocol`, `tools`, `ros2`, `docs`.
- **C++:** formatted with the root `.clang-format` (Google style, 100 columns). Naming follows
  `protocol.h`: types `PascalCase`, functions and variables `snake_case`, constants
  `kPascalCase`, everything shared in namespace `hg`.
- **Python:** 4-space indent, 100 columns. Tools use the standard library plus pyserial only.
- **Protocol changes:** `protocol.h` is the source of truth. Any change must be mirrored in
  `hg_teensy_bridge/protocol.py` (the only Python implementation), covered in
  `common/test/test_protocol.py`, and reflected in the message table in `docs/protocol.md`.
  Multi-byte fields are little-endian; payloads are at most 64 bytes.
- **Bridge heartbeat:** `teensy_bridge` sends HEARTBEAT from a timer on its executor, in the
  default callback group. Never move it to a separate thread or callback group: a stalled node
  must stop the heartbeat so the Teensy watchdog trips.
- **Firmware:** the main loop must never block (no `delay()`, no `while (!Serial)`). The serial
  port for the link is chosen by the `LINK` macro in `firmware/src/main.cpp`.
- **Decisions:** record significant decisions as ADRs in `docs/decisions/NNNN-title.md`.
- **Docs:** keep them factual. Do not describe planned features as done.
- **Secrets and personal data:** never commit tokens, credentials, Wi-Fi settings, SSH keys,
  `.env` files, face-enrollment images, maps, event databases or recordings. `.gitignore` covers
  these; do not force-add them. Use placeholders (`<user>`, `<hostname>`, `<pi-ip>`) in docs.

## Hardware cautions

- **Teensy 4.1 I/O is 3.3 V only and not 5 V tolerant.** Never connect a 5 V signal to a Teensy
  pin.
- **Never touch Raspberry Pi header pins 2 and 4.** They are 5 V; shorting them to a GPIO pin can
  destroy the Pi.
- **Do not upload firmware to the Teensy without asking the owner first.**
- Ask before running `sudo` or installing system packages on the Pi.
- **Servo torque rules (`docs/servo-motion.md`). Do not weaken any of them without the owner's
  explicit go-ahead:**
  - Everything is limp at boot. Torque only after an explicit SIT, STAND, WALK or JOINT_TARGET.
  - A joint that is not calibrated never gets torque.
  - Torque is enabled only after the servo has reported a goal equal to its measured position.
  - Every target is clamped to the joint limits and rate-limited in the firmware, whatever the
    Pi sends.
  - Servo faults (temperature, current, missing, torque lost) latch and remove torque without
    the Pi.
  - One reading never latches a fault (`docs/servo-bus.md`): a reply must match its request, a
    reading with an impossible temperature is a read error, and a temperature fault needs three
    readings in a row. The thresholds (65 C, 70 C, 3.5 A for 500 ms) stay as they are.
- **Never write a servo's own EEPROM** (ID, baud rate, angle limits, offset). `ServoBus` only
  allows writes to torque enable (0 or 1) and the goal registers (40 to 47); do not widen that.
  Never write 128 to torque enable: it stores an offset in the servo.
- The servo bus must never stall the 200 Hz control loop: no bus I/O in the timer interrupt, at
  most one sync write each for torque off, goals and torque on plus one read per control tick,
  no blocking calls (`flush()`, waiting for a reply). A new request never starts while the
  previous one can still be answered (2 ms reply window, then a silent line). The only blocking
  call in the firmware is saving the calibration, which is refused unless every servo is limp.
- Only one program can use `/dev/ttyACM0` at a time. Keep ModemManager disabled, because it
  probes new serial devices.

## Working style: fast by default, careful where it matters

I value short turnaround. I test on the real hardware myself, and that is usually
faster than you simulating it. Scale your effort to the risk of the change.

### Risk tiers
- Low risk: docs, comments, README, config tweaks, CI version bumps, renames,
  formatting, small obvious edits.
  Just make the change, commit, push and report. No tests, no CI wait, no plan
  approval.
- Medium risk: new code in an existing module, ROS 2 nodes, Python tools, launch
  and parameter files.
  State the plan in two or three lines and proceed. Run at most one quick check
  (the directly relevant existing test, or a compile or syntax check). No new test
  harness and no simulation.
- High risk: the serial protocol (framing, CRC, message layouts), any code shared
  by the Teensy and the Pi, safety logic (watchdog, fault handling, torque,
  current and joint limits), kinematics and gait math, and anything that could
  damage hardware or lose data.
  Be thorough here. Think it through, write or extend tests, run them, and tell me
  exactly what was and was not verified.

### Do not do these unless I ask or the change is high risk
- Build fake devices, pseudo-terminals or simulators to exercise code.
- Inject bugs to prove a test works, run sanitizers, or compile against several
  language standards.
- Check that external links resolve.
- Wait for or poll CI. Push and move on. I will tell you if a run goes red.

### Hand off to me
Anything that is faster on my side is mine: uploading firmware, running anything
on the Pi or the Teensy, checking LEDs, test_link.py, colcon build, ROS runtime
checks. Give me the exact commands and the expected result in a few lines, then
stop.

### Limits and approvals
- If verification of a non-high-risk change would take more than about two
  minutes, skip it and tell me what to run instead.
- Ask first only for high-risk changes and for anything destructive: rewriting
  history, force pushing, deleting files.
- For high-risk or unusually complex requests, first remind me to switch the
  session to the most capable model if it is not already running on it, and wait
  for my go-ahead before starting.

### Reports
Ten lines or fewer: what changed, what was verified (one line), what I need to
run. No long tables.

### One rule that never relaxes
Never say something was verified when it was not. "Not tested, please run X" is
always acceptable and is better than slow self-testing.
