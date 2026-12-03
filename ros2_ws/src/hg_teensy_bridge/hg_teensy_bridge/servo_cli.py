# SPDX-License-Identifier: Apache-2.0
"""servo: command-line tool for joint calibration and single-joint tests.

It talks to the running teensy_bridge node, which owns the serial port:

    ros2 run hg_teensy_bridge servo show
    ros2 run hg_teensy_bridge servo lie
    ros2 run hg_teensy_bridge servo sit
    ros2 run hg_teensy_bridge servo stand
    ros2 run hg_teensy_bridge servo calibrate fl_hip fl_knee
    ros2 run hg_teensy_bridge servo flip fl_knee
    ros2 run hg_teensy_bridge servo angle fl_knee 100
    ros2 run hg_teensy_bridge servo speed 30
    ros2 run hg_teensy_bridge servo clear-fault
    ros2 run hg_teensy_bridge servo restore
    ros2 run hg_teensy_bridge servo off
    ros2 run hg_teensy_bridge servo walk 0.04
    ros2 run hg_teensy_bridge servo stop

Every command prints the Teensy's answer and exits with 0 only if it was accepted. The posture
commands (lie, sit, stand) send one mode request each: when the Teensy refuses it, they say why
and which command to run next.
"""

from __future__ import annotations

import argparse
import sys
import time
from typing import Callable, Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from std_msgs.msg import String, UInt8, UInt16
from std_srvs.srv import Trigger

from hg_msgs.msg import ServoCommand
from hg_teensy_bridge import protocol

BRIDGE_TIMEOUT_S = 5.0  # Time allowed to find the teensy_bridge node.
ANSWER_TIMEOUT_S = 3.0  # Time allowed for the Teensy's answer to one command.
QUIET_S = 0.6  # RESTORE: stop collecting answers after this long without one.
STAND_TIMEOUT_S = 6.0  # walk: time allowed to reach STAND (LIE to STAND takes 1.6 s or more).
WALK_TIMEOUT_S = 4.0  # walk: time allowed to reach WALK from STAND (1 s).
STATUS_WAIT_S = 1.0  # Postures: time allowed for the first /teensy/mode and /teensy/faults.
POSTURE_TIMEOUT_S = 6.0  # Postures: time allowed for the mode to be reported after an OK.
BRIDGE_NODE_NAME = "teensy_bridge"
# Posture commands and the mode each one requests.
POSTURES = {
    "lie": protocol.MODE_LIE,
    "sit": protocol.MODE_SIT,
    "stand": protocol.MODE_STAND,
}
CMD_VEL_PERIOD_S = 0.1  # walk: /cmd_vel is published at 10 Hz.
LINK_STATUS_NAME = "teensy_bridge: Teensy link"

JOINT_HELP = "joint: " + ", ".join(protocol.JOINT_KEYS)


def joint_argument(text: str) -> int:
    """argparse type: a joint name such as fl_knee; returns its index."""
    key = text.lower()
    if key not in protocol.JOINT_KEYS:
        raise argparse.ArgumentTypeError(f"unknown joint '{text}' ({JOINT_HELP})")
    return protocol.JOINT_KEYS.index(key)


def posture_command(mode: int) -> str:
    """The command that requests a posture mode, for example "servo lie"."""
    return f"servo {protocol.mode_name(mode).lower()}"


def ack_result_of(answer: str) -> Optional[int]:
    """The ACK result code behind one /teensy/command_result text (the bridge ends the text
    with the result's name), or None if the text is not a Teensy answer."""
    for code, name in protocol.ACK_RESULT_NAMES.items():
        if answer.endswith(": " + name):
            return code
    return None


def explain_refusal(
    requested: int, result: int, mode: Optional[int], faults: Optional[int], answer: str
) -> str:
    """Why the Teensy refused a posture request, in plain words, with the next command to
    run. Worded from its answer (the ACK result) and its latest status (mode, fault bits)."""
    again = f"'{posture_command(requested)}'"
    mode_text = "unknown" if mode is None else protocol.mode_name(mode)
    if result == protocol.ACK_FAULT_LATCHED:
        if faults:
            names = protocol.decode_fault_bits(faults)
            what = f"faults {names} are latched" if "," in names else f"fault {names} is latched"
        else:
            what = "a fault is latched"
        steps = ["'servo clear-fault'"]
        # A torque-off fault leaves the mode at TORQUE_OFF, which only LIE leaves.
        if mode == protocol.MODE_TORQUE_OFF and requested != protocol.MODE_LIE:
            steps.append("'servo lie'")
        steps.append(again)
        return f"refused: {what}; run " + ", then ".join(steps)
    if result == protocol.ACK_BUSY:
        return (
            f"refused: a posture transition is in progress (mode {mode_text}); "
            f"wait a second or two, then run {again} again"
        )
    if result == protocol.ACK_NOT_ALLOWED:
        if mode == protocol.MODE_TORQUE_OFF:
            return "refused: mode is TORQUE_OFF; run 'servo lie' first"
        if mode == protocol.MODE_WALK:
            return f"refused: mode is WALK; run 'servo stop' first, then {again}"
        return f"refused: not allowed from mode {mode_text}; check 'servo show'"
    return f"refused: {answer}"


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="servo",
        description="Postures, joint calibration and single-joint tests. " + JOINT_HELP,
    )
    commands = parser.add_subparsers(dest="command", required=True, metavar="command")
    commands.add_parser("show", help="calibration and state of every joint")
    commands.add_parser("lie", help="request LIE: move to the lie pose, then go limp")
    commands.add_parser("sit", help="request SIT (gives torque)")
    commands.add_parser("stand", help="request STAND (gives torque)")
    sub = commands.add_parser(
        "calibrate",
        help="store the current position as the reference pose (hip 0 deg: femur vertical; "
        "knee 90 deg). The joints must be limp and held at that pose",
    )
    sub.add_argument("joints", nargs="+", type=joint_argument, metavar="joint")
    sub = commands.add_parser("flip", help="invert the direction sign of the joints")
    sub.add_argument("joints", nargs="+", type=joint_argument, metavar="joint")
    sub = commands.add_parser(
        "angle", help="drive one joint to an angle in degrees, until the next mode command"
    )
    sub.add_argument("joint", type=joint_argument)
    sub.add_argument("degrees", type=float)
    sub = commands.add_parser("speed", help="set the maximum joint speed in degrees per second")
    sub.add_argument("deg_per_s", type=float)
    commands.add_parser("clear-fault", help="clear latched faults")
    sub = commands.add_parser(
        "restore", help="send the calibration copy saved on the Pi back to the Teensy"
    )
    sub.add_argument("joints", nargs="*", type=joint_argument, metavar="joint")
    commands.add_parser("off", help="torque off on every servo, now")
    sub = commands.add_parser(
        "walk",
        help="walk until Ctrl-C: forward speed in m/s (0.08 to -0.05) and yaw rate in rad/s "
        "(+-0.25, positive turns left). Goes to STAND and WALK first if needed",
    )
    sub.add_argument("vx", type=float)
    sub.add_argument("wz", type=float, nargs="?", default=0.0)
    commands.add_parser("stop", help="stop walking: zero velocity, then back to STAND")
    return parser


class ServoCli(Node):
    def __init__(self) -> None:
        super().__init__("servo_cli")
        self.answers: list[str] = []
        self.diagnostics: Optional[DiagnosticArray] = None
        self._command_pub = self.create_publisher(ServoCommand, "/teensy/servo_command", 10)
        self._mode_pub = self.create_publisher(UInt8, "/teensy/cmd_mode", 10)
        self._cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.mode: Optional[int] = None  # Latest /teensy/mode.
        self._mode_sub = self.create_subscription(UInt8, "/teensy/mode", self._on_mode, 10)
        self.faults: Optional[int] = None  # Latest /teensy/faults (fault bits).
        self._faults_sub = self.create_subscription(UInt16, "/teensy/faults", self._on_faults, 10)
        self._clear_client = self.create_client(Trigger, "/teensy/clear_fault")
        self._answer_sub = self.create_subscription(
            String, "/teensy/command_result", self._on_answer, 10
        )
        self._diagnostics_sub = self.create_subscription(
            DiagnosticArray, "/diagnostics", self._on_diagnostics, 10
        )

    def _on_answer(self, msg: String) -> None:
        self.answers.append(msg.data)

    def _on_mode(self, msg: UInt8) -> None:
        self.mode = msg.data

    def _on_faults(self, msg: UInt16) -> None:
        self.faults = msg.data

    def _on_diagnostics(self, msg: DiagnosticArray) -> None:
        # Other nodes publish on /diagnostics too: keep only the bridge's arrays.
        if any(status.name == LINK_STATUS_NAME for status in msg.status):
            self.diagnostics = msg

    def spin_until(self, condition: Callable[[], bool], timeout_s: float) -> bool:
        """Spins until condition() is true. Returns False on timeout."""
        deadline = time.monotonic() + timeout_s
        while not condition():
            if time.monotonic() >= deadline:
                return False
            rclpy.spin_once(self, timeout_sec=0.05)
        return True

    def wait_for_bridge(self) -> bool:
        """Waits until the bridge is listening and its answers can be received."""

        def ready() -> bool:
            return (
                self._command_pub.get_subscription_count() > 0
                and self._mode_pub.get_subscription_count() > 0
                and self.count_publishers("/teensy/command_result") > 0
            )

        if not self.spin_until(ready, BRIDGE_TIMEOUT_S):
            return False
        self.spin_until(lambda: False, 0.3)  # Let the subscriptions finish matching.
        return True

    def bridge_count(self) -> int:
        """How many teensy_bridge nodes are on the ROS graph: by node name, and by publishers
        of /teensy/mode, which only the bridge publishes. There must be exactly one."""
        named = sum(1 for name in self.get_node_names() if name == BRIDGE_NODE_NAME)
        return max(named, self.count_publishers("/teensy/mode"))

    def request(self, send: Callable[[], object], collect_all: bool = False) -> bool:
        """Sends one command and prints the answer (collect_all: every answer until they stop).
        Returns True if every answer is OK."""
        self.answers.clear()
        send()
        if not self.spin_until(lambda: bool(self.answers), ANSWER_TIMEOUT_S):
            print("no answer. Is the Teensy connected? Check: ros2 topic echo /teensy/connected")
            return False
        while collect_all:
            count = len(self.answers)
            self.spin_until(lambda: len(self.answers) > count, QUIET_S)
            if len(self.answers) == count:
                break
        for answer in self.answers:
            print(answer)
        return all(answer.startswith("OK") for answer in self.answers)

    def send_servo_command(self, command: int, joint: int = 0, value: float = 0.0) -> None:
        msg = ServoCommand()
        msg.command = command
        msg.joint = joint
        msg.value = float(value)
        self._command_pub.publish(msg)

    def clear_fault(self) -> bool:
        if not self._clear_client.wait_for_service(timeout_sec=BRIDGE_TIMEOUT_S):
            print("service /teensy/clear_fault is not available")
            return False
        return self.request(lambda: self._clear_client.call_async(Trigger.Request()))

    def torque_off(self) -> bool:
        return self.request(lambda: self._mode_pub.publish(UInt8(data=protocol.MODE_TORQUE_OFF)))

    def set_mode(self, mode: int, timeout_s: float) -> bool:
        """Requests a mode, prints the answer and waits until the Teensy reports the mode."""
        if not self.request(lambda: self._mode_pub.publish(UInt8(data=mode))):
            return False
        if not self.spin_until(lambda: self.mode == mode, timeout_s):
            print(f"{protocol.mode_name(mode)} was not reached")
            return False
        return True

    def posture(self, mode: int) -> bool:
        """Requests LIE, SIT or STAND. Prints OK, or why the Teensy refused and the command to
        run next. One request only: it never goes through another mode by itself."""
        name = protocol.mode_name(mode)
        label = f"MODE {name}"
        # The latest status first: a refusal is explained from it.
        self.spin_until(lambda: self.mode is not None and self.faults is not None, STATUS_WAIT_S)
        self.answers.clear()
        self._mode_pub.publish(UInt8(data=mode))

        def answer() -> Optional[str]:
            return next((text for text in self.answers if label in text), None)

        if not self.spin_until(lambda: answer() is not None, ANSWER_TIMEOUT_S):
            if self.mode is None:
                print("timeout: no answer and no status from the Teensy. Check 'servo show'")
            else:
                print(f"timeout: no answer to {name} in {ANSWER_TIMEOUT_S:g} s. Check 'servo show'")
            return False
        text = answer() or ""
        result = ack_result_of(text)
        if result is None:  # The bridge could not send it (no serial port).
            print("failed: " + text.removeprefix("FAILED: "))
            return False
        if result == protocol.ACK_NO_CHANGE:
            print(f"OK: mode is already {name}")
            return True
        if result != protocol.ACK_OK:
            print(explain_refusal(mode, result, self.mode, self.faults, text))
            return False
        print(f"OK: {name} accepted")
        if not self.spin_until(lambda: self.mode == mode, POSTURE_TIMEOUT_S):
            mode_text = "unknown" if self.mode is None else protocol.mode_name(self.mode)
            faults_text = "unknown" if self.faults is None else protocol.decode_fault_bits(
                self.faults
            )
            print(
                f"timeout: {name} was accepted, but after {POSTURE_TIMEOUT_S:g} s the mode is "
                f"{mode_text} (faults: {faults_text}). Check 'servo show'"
            )
            return False
        print(f"mode is {name}")
        return True

    def walk(self, vx: float, wz: float) -> bool:
        """Enters WALK (through STAND if needed), then publishes /cmd_vel until Ctrl-C. The
        Teensy stops the gait by itself 0.5 s after the last command."""
        if not self.spin_until(lambda: self.mode is not None, ANSWER_TIMEOUT_S):
            print("no /teensy/mode. Is the Teensy connected?")
            return False
        if self.mode != protocol.MODE_WALK:
            if self.mode != protocol.MODE_STAND:
                print(f"mode is {protocol.mode_name(self.mode)}: going to STAND first")
                if not self.set_mode(protocol.MODE_STAND, STAND_TIMEOUT_S):
                    return False
            if not self.set_mode(protocol.MODE_WALK, WALK_TIMEOUT_S):
                return False
        print(
            f"walking: vx {vx:g} m/s, wz {wz:g} rad/s. Ctrl-C stops the feet; the mode stays "
            "WALK ('servo stop' returns to STAND)"
        )
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        try:
            while True:
                self._cmd_vel_pub.publish(msg)
                self.spin_until(lambda: False, CMD_VEL_PERIOD_S)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        # Ctrl-C: say "zero velocity" explicitly, so the gait stops at once. If ROS has already
        # shut down, the Teensy stops by itself when no velocity has arrived for 0.5 s.
        sent_zero = False
        try:
            for _ in range(3):
                self._cmd_vel_pub.publish(Twist())
                time.sleep(0.05)
            sent_zero = True
        except Exception:  # noqa: BLE001 (publishing after shutdown raises several types)
            pass
        if sent_zero:
            print("\nzero velocity sent: the feet return to their default positions")
        else:
            print("\nstopped publishing: the gait stops within a second")
        return True

    def stop(self) -> bool:
        """Zero velocity, then STAND if the robot is in WALK."""
        for _ in range(3):
            self._cmd_vel_pub.publish(Twist())
            self.spin_until(lambda: False, 0.05)
        if not self.spin_until(lambda: self.mode is not None, ANSWER_TIMEOUT_S):
            print("no /teensy/mode. Is the Teensy connected?")
            return False
        if self.mode != protocol.MODE_WALK:
            # `stop` only ends walking. It never requests a posture from another mode.
            text = f"mode is {protocol.mode_name(self.mode)}, not WALK: nothing to stop"
            if self.mode != protocol.MODE_STAND:
                text += " (zero velocity sent). To stand up, use 'servo stand'"
            print(text)
            return True
        # Accepted at once; STAND is reported after every foot is back at its default position.
        return self.set_mode(protocol.MODE_STAND, STAND_TIMEOUT_S)

    def show(self) -> bool:
        """Prints one line for the Teensy and a table with one row per joint."""
        if not self.spin_until(lambda: self.diagnostics is not None, ANSWER_TIMEOUT_S):
            print("no /diagnostics from teensy_bridge")
            return False
        rows = [
            ("joint", "servo", "present", "calibrated", "reference", "dir", "torque", "driven",
             "target", "measured", "temp", "read err", "rejected", "can drive")
        ]
        for status in self.diagnostics.status:
            values = {item.key: item.value for item in status.values}
            if status.name == LINK_STATUS_NAME:
                print(
                    f"Teensy: {values.get('link_state', '?')}, "
                    f"mode {values.get('mode_name', '?')}, faults {values.get('faults', '?')}, "
                    f"speed limit {values.get('speed_limit_deg_s', '?')} deg/s"
                )
                if values.get("fault_causes", "none") != "none":
                    print(f"fault causes: {values['fault_causes']}")
                continue
            fields = status.name.split(" ")
            if len(fields) < 2 or fields[0] != "servo" or not fields[1].isdigit():
                continue
            index = int(fields[1]) - 1
            if not 0 <= index < protocol.NUM_JOINTS:
                continue
            block = values.get("drive_block", "?")
            if values.get("driven") == "yes" or block == "none":
                can_drive = "yes"
            else:
                can_drive = f"no: {block}"
            target = values.get("target_deg", "?")
            if values.get("test_target") == "yes":
                target += " (test)"
            rows.append((
                protocol.JOINT_KEYS[index],
                str(index + 1),
                {"true": "yes", "false": "no"}.get(values.get("present", ""), "?"),
                values.get("calibrated", "?"),
                values.get("reference_raw", "?"),
                values.get("direction", "?"),
                values.get("torque", "?"),
                values.get("driven", "?"),
                target,
                values.get("measured_deg", "?"),
                values.get("temperature_c", "-"),
                values.get("read_errors", "?"),
                values.get("rejected_replies", "?"),
                can_drive,
            ))
        widths = [max(len(row[column]) for row in rows) for column in range(len(rows[0]))]
        for row in rows:
            print("  ".join(cell.ljust(width) for cell, width in zip(row, widths)).rstrip())
        return True


def run(node: ServoCli, options: argparse.Namespace) -> bool:
    if not node.wait_for_bridge():
        print("teensy_bridge is not running. Start it: ros2 launch hg_bringup robot.launch.py")
        return False
    bridges = node.bridge_count()
    if bridges > 1:
        print(
            f"WARNING: {bridges} teensy_bridge nodes are running. Only one can have the serial "
            "port; what is shown or answered here may come from the other one (it reports "
            "'no port'). Find them with: pgrep -af teensy_bridge"
        )
    command = options.command
    if command == "show":
        return node.show()
    if command in POSTURES:
        return node.posture(POSTURES[command])
    if command == "clear-fault":
        return node.clear_fault()
    if command == "off":
        return node.torque_off()
    if command == "walk":
        return node.walk(options.vx, options.wz)
    if command == "stop":
        return node.stop()
    if command == "speed":
        return node.request(
            lambda: node.send_servo_command(ServoCommand.SET_SPEED_LIMIT, 0, options.deg_per_s)
        )
    if command == "angle":
        return node.request(
            lambda: node.send_servo_command(ServoCommand.SET_ANGLE, options.joint, options.degrees)
        )
    if command == "restore":
        joints = options.joints or [ServoCommand.ALL_JOINTS]
        results = [
            node.request(lambda j=j: node.send_servo_command(ServoCommand.RESTORE, j), True)
            for j in joints
        ]
        return all(results)
    code = ServoCommand.CALIBRATE if command == "calibrate" else ServoCommand.FLIP_DIRECTION
    results = [node.request(lambda j=j: node.send_servo_command(code, j)) for j in options.joints]
    return all(results)


def main(args: Optional[list[str]] = None) -> None:
    arguments = remove_ros_args(args=sys.argv if args is None else args)
    options = build_parser().parse_args(arguments[1:])
    # Ctrl-C is handled here (KeyboardInterrupt), with ROS still running, so that `walk` can
    # send a zero velocity before it exits. Older rclpy versions fall back to the default.
    try:
        from rclpy.signals import SignalHandlerOptions

        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init(args=args)
    node = ServoCli()
    ok = False
    try:
        ok = run(node, options)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
