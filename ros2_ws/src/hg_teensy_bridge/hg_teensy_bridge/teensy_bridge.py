# SPDX-License-Identifier: Apache-2.0
"""teensy_bridge: ROS 2 node for the Pi <-> Teensy serial link.

Implements what the firmware supports today:
  - sends HEARTBEAT at heartbeat_rate_hz with an incrementing uint32 sequence;
  - sends MODE for each /teensy/cmd_mode message and CLEAR_FAULT for each /teensy/clear_fault
    service call;
  - sends CALIBRATION, JOINT_TARGET and SPEED_LIMIT for /teensy/servo_command messages (the
    `servo` command-line tool publishes them);
  - the Teensy decides whether to accept a command and answers with an ACK: every answer is
    logged and published as text on /teensy/command_result;
  - parses STATUS and publishes /teensy/mode, /teensy/faults, /teensy/connected and
    /diagnostics;
  - parses JOINT_STATE and publishes /joint_states (sensor_msgs/JointState, radians), with the
    joint names of the hg_description URDF. The angles are measured for joints whose servo is
    present and calibrated;
  - parses SERVO_STATE and JOINT_STATUS and adds one DiagnosticStatus per servo to /diagnostics;
    logs when a servo appears or goes missing, and the cause of every servo fault (FAULT);
  - keeps a copy of the joint calibration in a YAML file outside the repository. The Teensy's
    EEPROM is the source of truth: the copy follows it, and can be sent back (RESTORE);
  - sends CMD_VEL for /cmd_vel (the body velocity for WALK; the Teensy clamps it and stops the
    gait when none arrives for 0.5 s). While /cmd_vel messages keep arriving, the latest one is
    sent to the Teensy every 50 ms, so the gait never stops between two messages; 0.25 s after
    the last message the bridge stops sending and the Teensy's own timeout ends the gait;
  - parses SERVO_STATS and reports the servo bus health per servo (read errors, rejected
    replies) in /diagnostics, and logs when a counter goes up;
  - for the model of the robot (Foxglove, RViz): publishes the joint targets on /joint_targets
    and the transform world -> base_link from BODY_STATE, which is where the firmware puts the
    body: the commanded motion integrated over time, with the gait's body shift, roll and
    height. It is not a measurement.

Safety: the heartbeat tells the Teensy that the Pi-side software is alive; the firmware raises
HEARTBEAT_LOST after 500 ms without one. The heartbeat is therefore sent from a timer on this
node's executor, in the same (default, mutually exclusive) callback group as every other
callback, and never from a separate thread. If any callback of this node hangs, or the executor
stops spinning, heartbeats stop and the Teensy watchdog trips. On shutdown the heartbeat timer is
cancelled before the port is closed.

One bridge only: the port is opened with an exclusive lock. A port that is missing (Teensy
unplugged or rebooting) is retried every second. A port that exists but is locked by another
program, which is what a second teensy_bridge finds, ends this node with an error and a
non-zero exit code, so it never keeps running without a port next to the real bridge.
"""

from __future__ import annotations

import errno
import math
import os
import sys
import time
from typing import Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped, Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String, UInt8, UInt16
from std_srvs.srv import Trigger

import serial
import yaml
from tf2_ros import TransformBroadcaster

from hg_msgs.msg import ServoCommand
from hg_teensy_bridge import protocol

READ_PERIOD_S = 0.01  # Serial poll period (non-blocking reads).
RECONNECT_PERIOD_S = 1.0  # Retry period while the port is missing.
CONNECTED_PERIOD_S = 0.5  # /teensy/connected publish period (2 Hz), plus on change.
DIAGNOSTICS_PERIOD_S = 1.0  # /diagnostics publish period.
WRITE_TIMEOUT_S = 0.02  # Upper bound on a heartbeat write if the OS transmit buffer is full.
MAX_READ_BYTES = 4096  # Upper bound on bytes read per poll.
SERVO_STALE_S = 1.0  # SERVO_STATE (10 Hz per servo) older than this is reported as stale.
SERVO_WARN_TEMP_C = 60  # Servo diagnostics: WARN at or above this temperature ...
SERVO_ERROR_TEMP_C = 70  # ... and ERROR at or above this one.
QUEUE_PERIOD_S = 0.05  # Queued frames (RESTORE) and the held CMD_VEL are sent once per period.
CMD_VEL_HOLD_S = 0.25  # The latest /cmd_vel is re-sent for this long after it arrived.
WORLD_FRAME = "world"  # Fixed frame of the model: the ground.
BASE_FRAME = "base_link"  # Root link of the hg_description URDF.
DEFAULT_CALIBRATION_FILE = "~/.config/home_guardian/servo_calibration.yaml"
CALIBRATION_FILE_HEADER = (
    "# Home Guardian joint calibration: the Pi's copy, written by teensy_bridge.\n"
    "# The Teensy's EEPROM is the source of truth. Send this copy back to the Teensy with:\n"
    "#   ros2 run hg_teensy_bridge servo restore\n"
)

# URDF joint names (hg_description) in JOINT_STATE order: FL hip, FL knee, FR hip, ... RR knee.
# The URDF joint values equal the firmware hip and knee angles (docs/kinematics.md).
JOINT_NAMES = [
    f"{leg}_{joint}_joint" for leg in ("fl", "fr", "rl", "rr") for joint in ("hip", "knee")
]


class PortInUseError(RuntimeError):
    """The serial port exists, but another program holds its exclusive lock."""


def locked_by_another_program(port_name: str, exc: BaseException) -> bool:
    """True if opening `port_name` failed because another program holds the port's exclusive
    lock: the port was opened, and pyserial's lock step was refused with EAGAIN. False when the
    port is missing or the open itself failed (unplugged, rebooting, no permission): those are
    retried."""
    if not os.path.exists(port_name) or "exclusively lock" not in str(exc):
        return False
    return getattr(exc, "errno", None) in (errno.EAGAIN, errno.EWOULDBLOCK, None)


def servo_name(index: int) -> str:
    """Diagnostics name of servo ID index + 1, for example "servo 2 FL knee"."""
    return f"servo {index + 1} {protocol.JOINT_ORDER[index]}"


def describe_fault(fault: int, joint: int, value: int) -> str:
    """Text for one FAULT message, for example "SERVO_OVERCURRENT: FL knee, 3900 mA"."""
    name = protocol.decode_fault_bits(fault)
    where = protocol.joint_label(joint)
    if fault in (protocol.FAULT_SERVO_HOT, protocol.FAULT_SERVO_OVERHEAT):
        return f"{name}: {where}, {value} C"
    if fault == protocol.FAULT_SERVO_OVERCURRENT:
        return f"{name}: {where}, {value} mA"
    if fault == protocol.FAULT_SERVO_TORQUE_LOST:
        detail = "lost torque while driven" if value else "did not take torque within 1 s"
        return f"{name}: {where}, {detail}"
    return f"{name}: {where}"


def load_calibration_file(path: str) -> dict[str, dict[str, int]]:
    """Reads the saved calibration copy: {joint key: {"reference": counts, "direction": +-1}}.
    Entries that are not valid are ignored. Raises OSError or yaml.YAMLError."""
    with open(path, encoding="utf-8") as stream:
        content = yaml.safe_load(stream)
    saved = {}
    joints = content.get("joints") if isinstance(content, dict) else None
    for key, entry in (joints or {}).items():
        if key not in protocol.JOINT_KEYS or not isinstance(entry, dict):
            continue
        reference, direction = entry.get("reference"), entry.get("direction")
        if (
            type(reference) is int
            and 0 <= reference <= protocol.SERVO_COUNTS_PER_REV - 1
            and direction in (1, -1)
        ):
            saved[key] = {"reference": reference, "direction": direction}
    return saved


def write_calibration_file(path: str, saved: dict[str, dict[str, int]]) -> None:
    """Writes the calibration copy; replaces the file in one step. Raises OSError."""
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    ordered = {key: saved[key] for key in protocol.JOINT_KEYS if key in saved}
    text = CALIBRATION_FILE_HEADER + yaml.safe_dump({"joints": ordered}, sort_keys=False)
    temporary = path + ".tmp"
    with open(temporary, "w", encoding="utf-8") as stream:
        stream.write(text)
    os.replace(temporary, path)


class TeensyBridge(Node):
    def __init__(self) -> None:
        super().__init__("teensy_bridge")

        self._port_name: str = self.declare_parameter("port", "/dev/ttyACM0").value
        self._baud: int = self.declare_parameter("baud", 115200).value
        heartbeat_rate_hz: float = self.declare_parameter("heartbeat_rate_hz", 20.0).value
        self._status_timeout_s: float = self.declare_parameter("status_timeout_s", 0.5).value
        calibration_file: str = self.declare_parameter(
            "calibration_file", DEFAULT_CALIBRATION_FILE
        ).value
        self._calibration_file = os.path.expanduser(calibration_file) if calibration_file else ""
        if heartbeat_rate_hz <= 0.0:
            raise ValueError(f"heartbeat_rate_hz must be > 0, got {heartbeat_rate_hz}")
        if self._status_timeout_s <= 0.0:
            raise ValueError(f"status_timeout_s must be > 0, got {self._status_timeout_s}")

        self._mode_pub = self.create_publisher(UInt8, "/teensy/mode", 10)
        self._faults_pub = self.create_publisher(UInt16, "/teensy/faults", 10)
        self._connected_pub = self.create_publisher(Bool, "/teensy/connected", 10)
        self._diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self._joint_state_pub = self.create_publisher(JointState, "/joint_states", 10)
        self._cmd_mode_sub = self.create_subscription(
            UInt8, "/teensy/cmd_mode", self._on_cmd_mode, 10
        )
        self._clear_fault_srv = self.create_service(
            Trigger, "/teensy/clear_fault", self._on_clear_fault
        )
        self._result_pub = self.create_publisher(String, "/teensy/command_result", 10)
        self._joint_targets_pub = self.create_publisher(JointState, "/joint_targets", 10)
        self._tf_broadcaster = TransformBroadcaster(self)
        self._cmd_vel_sub = self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 10)
        self._servo_command_sub = self.create_subscription(
            ServoCommand, "/teensy/servo_command", self._on_servo_command, 10
        )

        self._serial: Optional[serial.Serial] = None
        self._parser = protocol.FrameParser()
        self._crc_errors_previous = 0  # CRC errors counted by parsers of earlier connections.
        self._unavailable_reported = False

        self._sequence = 0
        self._heartbeats_sent = 0
        self._heartbeats_dropped = 0

        self._last_status_time: Optional[float] = None  # time.monotonic() of the last STATUS
        self._mode: Optional[int] = None
        self._fault_bits: Optional[int] = None
        self._connected = False
        self._status_in_window = 0
        self._window_start = time.monotonic()
        self._stopping = False

        # Latest SERVO_STATE entry per servo (index = ID - 1) and when it arrived:
        # (present, position, speed, load, current, voltage, temperature, status).
        self._servos: list[Optional[tuple]] = [None] * protocol.NUM_SERVOS
        self._servo_times = [0.0] * protocol.NUM_SERVOS
        self._servo_presence: Optional[list[bool]] = None  # As last logged.

        # Latest JOINT_STATUS: speed limit (deg/s) and per joint (flags, block, reference,
        # target_cdeg); latest JOINT_STATE angles (0.01 deg); causes of the latched servo faults.
        self._speed_limit_deg_s: Optional[float] = None
        self._joint_status: Optional[list[tuple[int, int, int, int]]] = None
        self._joint_positions_cdeg: Optional[list[int]] = None
        self._fault_causes: dict[int, str] = {}
        # Servo bus health: latest SERVO_STATS per servo (read_errors, rejected,
        # last_rejected_temperature, reply_time_max_us) and the lowest supply voltage seen.
        self._servo_stats: Optional[list[tuple[int, int, int, int]]] = None
        self._voltage_min: list[Optional[int]] = [None] * protocol.NUM_SERVOS
        # Latest /cmd_vel as (vx in mm/s, wz in mrad/s, time.monotonic() when it arrived).
        self._cmd_vel: Optional[tuple[int, int, float]] = None

        # The Pi's copy of the joint calibration, and frames waiting to be sent (RESTORE).
        self._saved_calibration: dict[str, dict[str, int]] = {}
        self._calibration_file_failed = False
        self._restore_hint_given = False
        self._tx_queue: list[tuple[str, bytes]] = []
        self._load_saved_calibration()

        # All timers use the node's default callback group (mutually exclusive) on the executor
        # that spins this node. Do not move the heartbeat to its own thread or callback group.
        self._heartbeat_timer = self.create_timer(1.0 / heartbeat_rate_hz, self._send_heartbeat)
        self._timers = [
            self._heartbeat_timer,
            self.create_timer(READ_PERIOD_S, self._poll_serial),
            self.create_timer(RECONNECT_PERIOD_S, self._ensure_port),
            self.create_timer(CONNECTED_PERIOD_S, self._publish_connected),
            self.create_timer(DIAGNOSTICS_PERIOD_S, self._publish_diagnostics),
            self.create_timer(QUEUE_PERIOD_S, self._send_queued),
        ]

        self.get_logger().info(
            f"port={self._port_name} baud={self._baud} heartbeat={heartbeat_rate_hz:g} Hz "
            f"status_timeout={self._status_timeout_s:g} s "
            f"calibration_file={self._calibration_file or '(none)'}"
        )
        self._ensure_port()
        self._publish_connected()

    # ------------------------------------------------------------------------------------------
    # Serial port handling
    # ------------------------------------------------------------------------------------------

    def _ensure_port(self) -> None:
        """Opens the port if it is closed; detects a port that has disappeared. Raises
        PortInUseError, which ends the node, if another program has the port."""
        if self._stopping:
            return
        if self._serial is not None:
            if not os.path.exists(self._port_name):
                self._port_lost("device node disappeared")
            return
        try:
            port = serial.Serial(
                self._port_name,
                self._baud,
                timeout=0,  # Non-blocking reads.
                write_timeout=WRITE_TIMEOUT_S,
                exclusive=True,
            )
        except (serial.SerialException, OSError, ValueError) as exc:
            if locked_by_another_program(self._port_name, exc):
                self.get_logger().error(
                    f"{self._port_name} exists but another program has it open ({exc}). "
                    "A second teensy_bridge is probably running, and only one program can use "
                    "the port. Find it with: pgrep -af teensy_bridge. This node exits now."
                )
                raise PortInUseError(self._port_name) from exc
            if not self._unavailable_reported:
                self.get_logger().warning(
                    f"cannot open {self._port_name}: {exc}; retrying every "
                    f"{RECONNECT_PERIOD_S:g} s"
                )
                self._unavailable_reported = True
            return
        try:
            port.reset_input_buffer()
        except (serial.SerialException, OSError):
            pass
        self._serial = port
        self._crc_errors_previous += self._parser.crc_errors
        self._parser = protocol.FrameParser()
        self._unavailable_reported = False
        self.get_logger().info(f"opened {self._port_name}")

    def _port_lost(self, reason: object) -> None:
        if self._serial is not None:
            try:
                self._serial.close()
            except (serial.SerialException, OSError):
                pass
            self._serial = None
        self._last_status_time = None
        # Forget the servo states: after a reconnect the presence summary is logged again.
        self._servos = [None] * protocol.NUM_SERVOS
        self._servo_presence = None
        self._joint_status = None
        self._joint_positions_cdeg = None
        self._speed_limit_deg_s = None
        self._fault_causes = {}
        self._servo_stats = None
        self._voltage_min = [None] * protocol.NUM_SERVOS
        self._restore_hint_given = False
        self._tx_queue = []
        if not self._unavailable_reported:
            self.get_logger().warning(
                f"lost {self._port_name}: {reason}; retrying every {RECONNECT_PERIOD_S:g} s"
            )
            self._unavailable_reported = True
        self._update_connected()

    # ------------------------------------------------------------------------------------------
    # Heartbeat (safety-relevant: see module docstring)
    # ------------------------------------------------------------------------------------------

    def _send_heartbeat(self) -> None:
        if self._stopping or self._serial is None:
            return
        frame = protocol.encode_frame(protocol.HEARTBEAT, protocol.pack_heartbeat(self._sequence))
        if self._write_frame(frame):
            self._sequence = (self._sequence + 1) & 0xFFFFFFFF
            self._heartbeats_sent += 1
        else:
            self._heartbeats_dropped += 1  # Skipped, never queued.

    def _write_frame(self, frame: bytes) -> bool:
        """Writes one frame; returns True only if it was written completely."""
        if self._stopping or self._serial is None:
            return False
        try:
            written = self._serial.write(frame)
        except serial.SerialTimeoutException:
            return False  # OS transmit buffer full (the Teensy is not reading).
        except (serial.SerialException, OSError) as exc:
            self._port_lost(exc)
            return False
        return written == len(frame)

    # ------------------------------------------------------------------------------------------
    # Commands
    # ------------------------------------------------------------------------------------------

    def _report(self, ok: bool, text: str) -> None:
        """Logs the outcome of a command and publishes it on /teensy/command_result as
        "OK: ..." or "FAILED: ..."."""
        if ok:
            self.get_logger().info(text)
        else:
            self.get_logger().warning(text)
        self._result_pub.publish(String(data=("OK: " if ok else "FAILED: ") + text))

    def _send_command(self, label: str, msg_type: int, payload: bytes = b"") -> bool:
        """Sends one command frame. The Teensy's ACK is reported when it arrives."""
        if self._write_frame(protocol.encode_frame(msg_type, payload)):
            self.get_logger().info(f"sent {label}")
            return True
        self._report(False, f"{label} not sent: serial port unavailable")
        return False

    def _on_cmd_mode(self, msg: UInt8) -> None:
        mode = msg.data
        name = protocol.mode_name(mode)
        if mode not in protocol.MODE_NAMES:
            self.get_logger().warning(f"cmd_mode {name}: unknown mode; the Teensy will reject it")
        self._send_command(f"MODE {name}", protocol.MODE, protocol.pack_mode(mode))

    def _on_clear_fault(
        self, request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        del request  # Trigger requests are empty.
        if self._send_command("CLEAR_FAULT", protocol.CLEAR_FAULT):
            response.success = True
            response.message = (
                "CLEAR_FAULT sent; the Teensy clears faults only while heartbeats are healthy. "
                "Its answer is published on /teensy/command_result."
            )
        else:
            response.success = False
            response.message = "CLEAR_FAULT not sent: serial port unavailable"
        return response

    def _on_cmd_vel(self, msg: Twist) -> None:
        """Body velocity for WALK: forward speed and yaw rate. Streamed, so nothing is logged.
        The Teensy clamps the values and treats a command older than 0.5 s as zero."""
        vx, wz = msg.linear.x * 1000.0, msg.angular.z * 1000.0  # mm/s, mrad/s
        if not (math.isfinite(vx) and math.isfinite(wz)):
            return
        vx_mm_s = max(-32768, min(32767, int(round(vx))))
        wz_mrad_s = max(-32768, min(32767, int(round(wz))))
        self._cmd_vel = (vx_mm_s, wz_mrad_s, time.monotonic())
        self._send_cmd_vel()

    def _send_cmd_vel(self) -> None:
        """Sends the latest /cmd_vel while it is fresh. Called for every message and every
        50 ms, so the Teensy hears a velocity at least that often during walking, whatever
        the rate or jitter of /cmd_vel."""
        if self._cmd_vel is None:
            return
        vx_mm_s, wz_mrad_s, received = self._cmd_vel
        if time.monotonic() - received > CMD_VEL_HOLD_S:
            self._cmd_vel = None  # The publisher stopped: the Teensy's timeout ends the gait.
            return
        payload = protocol.pack_cmd_vel(vx_mm_s, wz_mrad_s)
        self._write_frame(protocol.encode_frame(protocol.CMD_VEL, payload))

    def _on_servo_command(self, msg: ServoCommand) -> None:
        command, joint, value = msg.command, msg.joint, float(msg.value)
        if command == ServoCommand.SET_SPEED_LIMIT:
            if not math.isfinite(value) or value <= 0.0:
                self._report(False, f"SPEED_LIMIT: invalid speed {value}")
                return
            speed = min(int(round(value * 10.0)), 0xFFFF)
            payload = protocol.pack_speed_limit(speed)
            self._send_command(f"SPEED_LIMIT {value:g} deg/s", protocol.SPEED_LIMIT, payload)
            return
        if command == ServoCommand.RESTORE:
            self._queue_restore(joint)
            return
        if joint >= protocol.NUM_JOINTS:
            self._report(False, f"servo command {command}: unknown joint {joint}")
            return
        label = protocol.JOINT_ORDER[joint]

        if command == ServoCommand.CALIBRATE:
            payload = protocol.pack_calibration(protocol.CAL_CAPTURE, joint)
            self._send_command(f"CALIBRATION capture {label}", protocol.CALIBRATION, payload)
        elif command == ServoCommand.FLIP_DIRECTION:
            if self._joint_status is None:
                self._report(False, f"flip {label}: no JOINT_STATUS from the Teensy yet")
                return
            negative = bool(self._joint_status[joint][0] & protocol.JOINT_DIRECTION_NEGATIVE)
            direction = 1 if negative else -1
            payload = protocol.pack_calibration(protocol.CAL_SET_DIRECTION, joint, direction)
            self._send_command(
                f"CALIBRATION direction {label} {direction:+d}", protocol.CALIBRATION, payload
            )
        elif command == ServoCommand.SET_ANGLE:
            if not math.isfinite(value) or abs(value) > 327.0:
                self._report(False, f"JOINT_TARGET {label}: invalid angle {value}")
                return
            payload = protocol.pack_joint_target(joint, int(round(value * 100.0)))
            name = f"JOINT_TARGET {label} {value:g} deg"
            self._send_command(name, protocol.JOINT_TARGET, payload)
        else:
            self._report(False, f"unknown servo command {command}")

    def _queue_restore(self, joint: int) -> None:
        """Queues one CALIBRATION restore per saved joint (all, or the one given)."""
        if joint == ServoCommand.ALL_JOINTS:
            keys = [key for key in protocol.JOINT_KEYS if key in self._saved_calibration]
        elif joint < protocol.NUM_JOINTS:
            keys = [k for k in (protocol.JOINT_KEYS[joint],) if k in self._saved_calibration]
        else:
            keys = []
        if not keys:
            self._report(
                False, f"restore: no saved calibration for that in {self._calibration_file}"
            )
            return
        for key in keys:
            index = protocol.JOINT_KEYS.index(key)
            entry = self._saved_calibration[key]
            payload = protocol.pack_calibration(
                protocol.CAL_RESTORE, index, entry["direction"], entry["reference"]
            )
            label = (
                f"CALIBRATION restore {protocol.JOINT_ORDER[index]} "
                f"(reference {entry['reference']}, direction {entry['direction']:+d})"
            )
            self._tx_queue.append((label, protocol.encode_frame(protocol.CALIBRATION, payload)))

    def _send_queued(self) -> None:
        """Every 50 ms: re-sends the held /cmd_vel, and sends one queued frame, so the Teensy
        stores them one at a time."""
        if self._stopping:
            return
        self._send_cmd_vel()
        if not self._tx_queue:
            return
        label, frame = self._tx_queue.pop(0)
        if self._write_frame(frame):
            self.get_logger().info(f"sent {label}")
        else:
            self._tx_queue = []
            self._report(False, f"{label} not sent: serial port unavailable")

    # ------------------------------------------------------------------------------------------
    # Calibration copy on the Pi
    # ------------------------------------------------------------------------------------------

    def _load_saved_calibration(self) -> None:
        if not self._calibration_file or not os.path.exists(self._calibration_file):
            return
        try:
            self._saved_calibration = load_calibration_file(self._calibration_file)
        except (OSError, yaml.YAMLError) as exc:
            self.get_logger().warning(f"cannot read {self._calibration_file}: {exc}")
            return
        self.get_logger().info(
            f"saved calibration copy: {', '.join(self._saved_calibration) or 'empty'}"
        )

    def _update_saved_calibration(self, joints: list[tuple[int, int, int, int]]) -> None:
        """Makes the copy follow the Teensy. A joint the Teensy reports as not calibrated keeps
        its saved entry, so a wiped Teensy never erases the copy."""
        if not self._calibration_file:
            return
        merged = dict(self._saved_calibration)
        only_saved = []
        for key, (flags, _block, reference, _target) in zip(protocol.JOINT_KEYS, joints):
            if flags & protocol.JOINT_CALIBRATED:
                direction = -1 if flags & protocol.JOINT_DIRECTION_NEGATIVE else 1
                merged[key] = {"reference": reference, "direction": direction}
            elif key in merged:
                only_saved.append(key)
        if only_saved and not self._restore_hint_given:
            self._restore_hint_given = True
            self.get_logger().warning(
                f"the Teensy has no calibration for {', '.join(only_saved)} but a saved copy "
                "exists; send it with: ros2 run hg_teensy_bridge servo restore"
            )
        if merged == self._saved_calibration:
            return
        self._saved_calibration = merged
        try:
            write_calibration_file(self._calibration_file, merged)
        except OSError as exc:
            if not self._calibration_file_failed:
                self.get_logger().warning(f"cannot write {self._calibration_file}: {exc}")
            self._calibration_file_failed = True
            return
        self._calibration_file_failed = False
        self.get_logger().info(f"calibration copy saved to {self._calibration_file}")

    # ------------------------------------------------------------------------------------------
    # STATUS
    # ------------------------------------------------------------------------------------------

    def _poll_serial(self) -> None:
        if self._serial is not None:
            data = b""
            try:
                waiting = self._serial.in_waiting
                if waiting:
                    data = self._serial.read(min(waiting, MAX_READ_BYTES))
            except (serial.SerialException, OSError) as exc:
                self._port_lost(exc)
            for msg_type, payload in self._parser.feed(data):
                if msg_type == protocol.STATUS:
                    self._handle_status(payload)
                elif msg_type == protocol.JOINT_STATE:
                    self._handle_joint_state(payload)
                elif msg_type == protocol.SERVO_STATE:
                    self._handle_servo_state(payload)
                elif msg_type == protocol.JOINT_STATUS:
                    self._handle_joint_status(payload)
                elif msg_type == protocol.BODY_STATE:
                    self._handle_body_state(payload)
                elif msg_type == protocol.SERVO_STATS:
                    self._handle_servo_stats(payload)
                elif msg_type == protocol.ACK:
                    self._handle_ack(payload)
                elif msg_type == protocol.FAULT:
                    self._handle_fault(payload)
        self._update_connected()

    def _handle_joint_state(self, payload: bytes) -> None:
        joints = protocol.unpack_joint_state(payload)
        if joints is None:
            return
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        # Position in 0.01 deg -> rad: measured where the servo is present and calibrated,
        # otherwise the commanded posture angle. Current and temperature are in /diagnostics.
        self._joint_positions_cdeg = [position_cdeg for position_cdeg, _, _ in joints]
        msg.position = [math.radians(cdeg / 100.0) for cdeg in self._joint_positions_cdeg]
        self._joint_state_pub.publish(msg)

    def _handle_joint_status(self, payload: bytes) -> None:
        decoded = protocol.unpack_joint_status(payload)
        if decoded is None:
            return
        speed_limit, joints = decoded
        self._speed_limit_deg_s = speed_limit / 10.0
        self._joint_status = joints
        self._update_saved_calibration(joints)
        # The angles the joints are driven to (posture, gait or test target), for plots.
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = JOINT_NAMES
        msg.position = [math.radians(target_cdeg / 100.0) for _, _, _, target_cdeg in joints]
        self._joint_targets_pub.publish(msg)

    def _handle_body_state(self, payload: bytes) -> None:
        """Publishes world -> base_link: where the firmware puts the body over the ground."""
        decoded = protocol.unpack_body_state(payload)
        if decoded is None:
            return
        x, y, z, roll, pitch, yaw = decoded
        # Half angles, from 0.01 deg.
        half_roll, half_pitch, half_yaw = (math.radians(a / 200.0) for a in (roll, pitch, yaw))
        cr, sr = math.cos(half_roll), math.sin(half_roll)
        cp, sp = math.cos(half_pitch), math.sin(half_pitch)
        cy, sy = math.cos(half_yaw), math.sin(half_yaw)
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = WORLD_FRAME
        transform.child_frame_id = BASE_FRAME
        transform.transform.translation.x = x * 1e-4  # 0.1 mm -> m
        transform.transform.translation.y = y * 1e-4
        transform.transform.translation.z = z * 1e-4
        # Roll, pitch, yaw (about x, y, z of the fixed frame) as a quaternion.
        transform.transform.rotation.w = cr * cp * cy + sr * sp * sy
        transform.transform.rotation.x = sr * cp * cy - cr * sp * sy
        transform.transform.rotation.y = cr * sp * cy + sr * cp * sy
        transform.transform.rotation.z = cr * cp * sy - sr * sp * cy
        self._tf_broadcaster.sendTransform(transform)

    def _handle_ack(self, payload: bytes) -> None:
        """Reports the Teensy's answer to a command."""
        decoded = protocol.unpack_ack(payload)
        if decoded is None:
            return
        command, result, joint, value = decoded
        text = protocol.COMMAND_NAMES.get(command, f"command 0x{command:02X}")
        if command == protocol.MODE:
            text += f" {protocol.mode_name(value)}"
        elif joint != protocol.NO_JOINT:
            text += f" {protocol.joint_label(joint)}"
        applied = result in (protocol.ACK_OK, protocol.ACK_NO_CHANGE)
        if command == protocol.CALIBRATION and result == protocol.ACK_RANGE_ERROR:
            text += (
                f": stored (reference {value}), but the joint range does not fit the servo range "
                "with this direction, so the joint will not get torque. Flip the direction or "
                "remount the horn."
            )
            self._report(False, text)
            return
        if command == protocol.JOINT_TARGET and result == protocol.ACK_NOT_ALLOWED:
            self._report(
                False, text + ": refused in TORQUE_OFF (request LIE first) and while walking"
            )
            return
        text += f": {protocol.ack_result_name(result)}"
        if command == protocol.CALIBRATION and applied:
            text += f" (reference {value})"
        elif command == protocol.JOINT_TARGET and applied:
            text += f" (target {value / 100.0:.1f} deg)"
        elif command == protocol.SPEED_LIMIT and applied:
            text += f" ({value / 10.0:g} deg/s)"
        self._report(applied, text)

    def _handle_fault(self, payload: bytes) -> None:
        """Logs the cause of a servo fault once, when it is first reported."""
        decoded = protocol.unpack_fault(payload)
        if decoded is None:
            return
        fault, joint, value = decoded
        text = describe_fault(fault, joint, value)
        if self._fault_causes.get(fault) != text:
            self._fault_causes[fault] = text
            self.get_logger().error(f"servo fault: {text}")

    def _handle_servo_state(self, payload: bytes) -> None:
        decoded = protocol.unpack_servo_state(payload)
        if decoded is None:
            return
        first_id, servos = decoded
        now = time.monotonic()
        for offset, servo in enumerate(servos):
            index = first_id - 1 + offset
            self._servos[index] = servo
            self._servo_times[index] = now
            present, voltage = servo[0], servo[5]
            lowest = self._voltage_min[index]
            if present and (lowest is None or voltage < lowest):
                self._voltage_min[index] = voltage
        self._log_servo_presence()

    def _handle_servo_stats(self, payload: bytes) -> None:
        """Servo bus health counters. Logs when one has gone up (at most once per second)."""
        stats = protocol.unpack_servo_stats(payload)
        if stats is None:
            return
        previous = self._servo_stats
        self._servo_stats = stats
        if previous is None:
            return
        for index, (now, before) in enumerate(zip(stats, previous)):
            read_errors, rejected, last_temperature, _ = now
            if rejected > before[1]:
                self.get_logger().warning(
                    f"{servo_name(index)}: {rejected - before[1]} reply(ies) rejected "
                    f"({rejected} since boot); last rejected temperature {last_temperature} C"
                )
            if read_errors > before[0]:
                self.get_logger().warning(
                    f"{servo_name(index)}: {read_errors - before[0]} read(s) without a reply "
                    f"({read_errors} since boot)"
                )

    def _log_servo_presence(self) -> None:
        """Logs one summary when all servo states are first known, then only changes."""
        if any(servo is None for servo in self._servos):
            return  # Wait until both SERVO_STATE groups have arrived.
        present = [bool(servo[0]) for servo in self._servos]
        if self._servo_presence is None:
            found = [servo_name(i) for i, here in enumerate(present) if here]
            missing = [str(i + 1) for i, here in enumerate(present) if not here]
            self.get_logger().info(
                f"servos present: {', '.join(found) or 'none'}; "
                f"missing IDs: {', '.join(missing) or 'none'}"
            )
        else:
            for i, (was, here) in enumerate(zip(self._servo_presence, present)):
                if here and not was:
                    self.get_logger().info(f"{servo_name(i)}: present")
                elif was and not here:
                    self.get_logger().warning(f"{servo_name(i)}: missing")
        self._servo_presence = present

    def _handle_status(self, payload: bytes) -> None:
        status = protocol.unpack_status(payload)
        if status is None:
            return
        mode, _gait_phase, fault_bits = status
        self._last_status_time = time.monotonic()
        self._status_in_window += 1
        self._mode = mode
        self._fault_bits = fault_bits
        # Forget the cause of a fault that has been cleared, so a new one is logged again.
        self._fault_causes = {f: t for f, t in self._fault_causes.items() if f & fault_bits}
        self._mode_pub.publish(UInt8(data=mode))
        self._faults_pub.publish(UInt16(data=fault_bits))

    def _is_connected(self) -> bool:
        return (
            self._serial is not None
            and self._last_status_time is not None
            and time.monotonic() - self._last_status_time <= self._status_timeout_s
        )

    def _update_connected(self) -> None:
        """Publishes /teensy/connected immediately when the link state changes."""
        connected = self._is_connected()
        if connected == self._connected:
            return
        self._connected = connected
        if connected:
            self.get_logger().info("link up: receiving STATUS")
        else:
            self.get_logger().warning(f"link down: no STATUS for {self._status_timeout_s:g} s")
        self._connected_pub.publish(Bool(data=connected))

    def _publish_connected(self) -> None:
        """Periodic (2 Hz) publish of the current link state."""
        self._update_connected()  # Logs and publishes first if the state just changed.
        self._connected_pub.publish(Bool(data=self._connected))

    # ------------------------------------------------------------------------------------------
    # Diagnostics
    # ------------------------------------------------------------------------------------------

    def _publish_diagnostics(self) -> None:
        now = time.monotonic()
        elapsed = now - self._window_start
        status_rate = self._status_in_window / elapsed if elapsed > 0.0 else 0.0
        self._status_in_window = 0
        self._window_start = now

        faults = self._fault_bits
        if self._serial is None:
            level, link_state, message = DiagnosticStatus.ERROR, "no port", "port unavailable"
        elif not self._is_connected():
            level, link_state, message = DiagnosticStatus.ERROR, "no status", "no STATUS received"
        elif faults:
            level, link_state = DiagnosticStatus.WARN, "connected"
            message = f"faults: {protocol.decode_fault_bits(faults)}"
        else:
            level, link_state, message = DiagnosticStatus.OK, "connected", "connected"

        diag = DiagnosticStatus()
        diag.level = level
        diag.name = "teensy_bridge: Teensy link"
        diag.message = message
        diag.hardware_id = self._port_name
        diag.values = [
            KeyValue(key="link_state", value=link_state),
            KeyValue(key="status_rate_hz", value=f"{status_rate:.1f}"),
            KeyValue(key="mode", value="-" if self._mode is None else str(self._mode)),
            KeyValue(
                key="mode_name", value="-" if self._mode is None else protocol.mode_name(self._mode)
            ),
            KeyValue(key="fault_bits", value="-" if faults is None else f"0x{faults:04X}"),
            KeyValue(
                key="faults", value="-" if faults is None else protocol.decode_fault_bits(faults)
            ),
            KeyValue(
                key="crc_errors", value=str(self._crc_errors_previous + self._parser.crc_errors)
            ),
            KeyValue(key="heartbeats_sent", value=str(self._heartbeats_sent)),
            KeyValue(key="heartbeats_dropped", value=str(self._heartbeats_dropped)),
            KeyValue(
                key="speed_limit_deg_s",
                value="-" if self._speed_limit_deg_s is None else f"{self._speed_limit_deg_s:g}",
            ),
            KeyValue(key="fault_causes", value="; ".join(self._fault_causes.values()) or "none"),
        ]
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [diag] + [
            self._servo_diagnostics(index, now) for index in range(protocol.NUM_SERVOS)
        ]
        self._diag_pub.publish(array)

    def _bus_values(self, index: int) -> list[KeyValue]:
        """Servo bus health of one servo since the Teensy booted, from SERVO_STATS, and the
        lowest supply voltage the servo has reported since the link came up."""
        values = []
        if self._servo_stats is not None:
            read_errors, rejected, last_temperature, reply_time = self._servo_stats[index]
            values = [
                KeyValue(key="read_errors", value=str(read_errors)),
                KeyValue(key="rejected_replies", value=str(rejected)),
                KeyValue(
                    key="last_rejected_temp_c", value=str(last_temperature) if rejected else "-"
                ),
                KeyValue(key="reply_time_max_us", value=str(reply_time)),
            ]
        lowest = self._voltage_min[index]
        if lowest is not None:
            volts = lowest * protocol.SERVO_VOLTS_PER_COUNT
            values.append(KeyValue(key="voltage_min_v", value=f"{volts:.1f}"))
        return values

    def _joint_values(self, index: int) -> list[KeyValue]:
        """Calibration and motion state of one joint, from JOINT_STATUS and JOINT_STATE."""
        if self._joint_status is None:
            return []
        flags, block, reference, target_cdeg = self._joint_status[index]
        calibrated = bool(flags & protocol.JOINT_CALIBRATED)
        measured = "-"
        if flags & protocol.JOINT_MEASURED and self._joint_positions_cdeg is not None:
            measured = f"{self._joint_positions_cdeg[index] / 100.0:.1f}"
        return [
            KeyValue(key="calibrated", value="yes" if calibrated else "no"),
            KeyValue(
                key="direction", value="-1" if flags & protocol.JOINT_DIRECTION_NEGATIVE else "+1"
            ),
            KeyValue(key="reference_raw", value=str(reference) if calibrated else "-"),
            KeyValue(key="torque", value="on" if flags & protocol.JOINT_TORQUE_ON else "off"),
            KeyValue(key="driven", value="yes" if flags & protocol.JOINT_DRIVEN else "no"),
            KeyValue(
                key="test_target", value="yes" if flags & protocol.JOINT_TEST_TARGET else "no"
            ),
            KeyValue(key="target_deg", value=f"{target_cdeg / 100.0:.1f}"),
            KeyValue(key="measured_deg", value=measured),
            KeyValue(
                key="drive_block", value=protocol.JOINT_BLOCK_NAMES.get(block, f"code {block}")
            ),
        ]

    def _servo_diagnostics(self, index: int, now: float) -> DiagnosticStatus:
        """One servo's status: OK when present and normal, WARN from 60 C or with a status bit
        set, ERROR when missing or from 70 C, STALE without recent SERVO_STATE."""
        diag = DiagnosticStatus()
        diag.name = servo_name(index)
        diag.hardware_id = f"servo bus ID {index + 1}"
        servo = self._servos[index]
        if servo is None or now - self._servo_times[index] > SERVO_STALE_S:
            diag.level = DiagnosticStatus.STALE
            diag.message = "no SERVO_STATE from the Teensy"
            return diag
        present, position, speed, load, current, voltage, temperature, status = servo
        if not present:
            diag.level = DiagnosticStatus.ERROR
            diag.message = "missing"
            diag.values = (
                [KeyValue(key="present", value="false")]
                + self._bus_values(index)
                + self._joint_values(index)
            )
            return diag

        status_bits = protocol.decode_servo_status(status)
        if temperature >= SERVO_ERROR_TEMP_C:
            diag.level, diag.message = DiagnosticStatus.ERROR, f"temperature {temperature} C"
        elif temperature >= SERVO_WARN_TEMP_C:
            diag.level, diag.message = DiagnosticStatus.WARN, f"temperature {temperature} C"
        elif status:
            diag.level, diag.message = DiagnosticStatus.WARN, f"status: {status_bits}"
        else:
            diag.level, diag.message = DiagnosticStatus.OK, "ok"
        position_deg = position * 360.0 / protocol.SERVO_COUNTS_PER_REV
        diag.values = [
            KeyValue(key="present", value="true"),
            KeyValue(key="position_raw", value=str(position)),
            # The servo's own angle. The joint angle is measured_deg, below.
            KeyValue(key="position_deg", value=f"{position_deg:.1f}"),
            KeyValue(key="speed_raw", value=str(speed)),
            KeyValue(
                key="load_percent", value=f"{load * protocol.SERVO_LOAD_PERCENT_PER_COUNT:.1f}"
            ),
            KeyValue(
                key="current_ma", value=f"{current * protocol.SERVO_MILLIAMPS_PER_COUNT:.0f}"
            ),
            KeyValue(key="current_raw", value=str(current)),
            KeyValue(key="voltage_v", value=f"{voltage * protocol.SERVO_VOLTS_PER_COUNT:.1f}"),
            KeyValue(key="temperature_c", value=str(temperature)),
            KeyValue(key="status", value=f"0x{status:02X}"),
            KeyValue(key="status_bits", value=status_bits),
        ]
        diag.values += self._bus_values(index) + self._joint_values(index)
        return diag

    # ------------------------------------------------------------------------------------------
    # Shutdown
    # ------------------------------------------------------------------------------------------

    def stop(self) -> None:
        """Stops heartbeats first, then closes the port. Safe to call more than once."""
        self._stopping = True
        for timer in self._timers:
            timer.cancel()
        if self._serial is not None:
            try:
                self._serial.close()
            except (serial.SerialException, OSError):
                pass
            self._serial = None


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = None
    exit_code = 0
    try:
        node = TeensyBridge()
        # Single-threaded executor: every callback, including the heartbeat, runs here.
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except PortInUseError:
        exit_code = 1  # Already logged, at startup or from the reconnect timer.
    finally:
        if node is not None:
            node.stop()
            node.destroy_node()
        rclpy.try_shutdown()
    if exit_code:
        sys.exit(exit_code)


if __name__ == "__main__":
    main()
