// SPDX-License-Identifier: Apache-2.0
//
// sim_teensy: stands in for teensy_bridge and the Teensy in the Gazebo simulation.
//
// Runs the firmware's posture, joint motion and gait code (SimController, sim_controller.hpp)
// at 200 Hz on simulation time and sends the commanded joint angles to the ros2_control
// position controller in Gazebo (/leg_controller/commands). It uses the same topics as
// teensy_bridge, so `ros2 run hg_teensy_bridge servo lie|sit|stand|walk|stop` work against the
// simulation, and the Foxglove layout shows /joint_targets against the simulated /joint_states.
//
//   sub /teensy/cmd_mode         std_msgs/UInt8              Requested mode
//   sub /cmd_vel                 geometry_msgs/Twist         Body velocity for WALK (m/s, rad/s)
//   sub /teensy/servo_command    hg_msgs/ServoCommand        Answered "FAILED: not simulated"
//   pub /teensy/mode             std_msgs/UInt8              10 Hz
//   pub /teensy/faults           std_msgs/UInt16             10 Hz (always 0)
//   pub /teensy/connected        std_msgs/Bool               2 Hz (always true)
//   pub /teensy/command_result   std_msgs/String             Answers, worded as teensy_bridge's
//   pub /joint_targets           sensor_msgs/JointState      Commanded angles (rad), 50 Hz
//   pub /leg_controller/commands std_msgs/Float64MultiArray  Commanded angles (rad), 200 Hz

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "hg_msgs/msg/servo_command.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "sim_controller.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int16.hpp"
#include "std_msgs/msg/u_int8.hpp"

namespace {

constexpr double kDegToRad = M_PI / 180.0;
constexpr int64_t kTickNs = static_cast<int64_t>(hg::sim::kTickMs) * 1000000;
// After a pause (or a slow simulation) at most this many ticks are run at once; the rest are
// dropped, as if the robot had been frozen.
constexpr int kMaxCatchUpTicks = 20;

// Joint order of /joint_states, /joint_targets and the leg controller (JOINT_STATE order).
const std::array<std::string, 8> kJointNames = {"fl_hip_joint",  "fl_knee_joint", "fr_hip_joint",
                                                "fr_knee_joint", "rl_hip_joint",  "rl_knee_joint",
                                                "rr_hip_joint",  "rr_knee_joint"};

std::string mode_name(uint8_t mode) {
  switch (mode) {
    case 0:
      return "LIE";
    case 1:
      return "SIT";
    case 2:
      return "STAND";
    case 3:
      return "WALK";
    case 9:
      return "TORQUE_OFF";
    default:
      return "UNKNOWN(" + std::to_string(mode) + ")";
  }
}

// The answer texts of hg_teensy_bridge/protocol.py (ACK_RESULT_NAMES) for the results a MODE
// request can get, so that the servo tool understands them.
std::string ack_result_name(hg::AckResult result) {
  switch (result) {
    case hg::AckResult::kOk:
      return "OK";
    case hg::AckResult::kNoChange:
      return "no change";
    case hg::AckResult::kBadRequest:
      return "bad request";
    case hg::AckResult::kFaultLatched:
      return "refused: a fault is latched, clear it first";
    case hg::AckResult::kBusy:
      return "refused: a posture transition is in progress";
    case hg::AckResult::kNotAllowed:
      return "refused: not allowed in the current mode";
    default:
      return "result " + std::to_string(static_cast<int>(result));
  }
}

int16_t to_int16(double value) {
  return static_cast<int16_t>(std::clamp(std::lround(value), -32768L, 32767L));
}

rclcpp::Duration seconds(double s) { return rclcpp::Duration::from_seconds(s); }

class SimTeensy : public rclcpp::Node {
 public:
  SimTeensy() : Node("sim_teensy") {
    mode_pub_ = create_publisher<std_msgs::msg::UInt8>("/teensy/mode", 10);
    faults_pub_ = create_publisher<std_msgs::msg::UInt16>("/teensy/faults", 10);
    connected_pub_ = create_publisher<std_msgs::msg::Bool>("/teensy/connected", 10);
    result_pub_ = create_publisher<std_msgs::msg::String>("/teensy/command_result", 10);
    targets_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_targets", 10);
    command_pub_ =
        create_publisher<std_msgs::msg::Float64MultiArray>("/leg_controller/commands", 10);

    mode_sub_ = create_subscription<std_msgs::msg::UInt8>(
        "/teensy/cmd_mode", 10, [this](const std_msgs::msg::UInt8& msg) { on_cmd_mode(msg); });
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", 10, [this](const geometry_msgs::msg::Twist& msg) { on_cmd_vel(msg); });
    servo_sub_ = create_subscription<hg_msgs::msg::ServoCommand>(
        "/teensy/servo_command", 10, [this](const hg_msgs::msg::ServoCommand&) {
          report(false, "servo command: calibration and joint tests are not simulated");
        });

    // On simulation time (use_sim_time) these follow Gazebo's /clock.
    tick_timer_ = rclcpp::create_timer(this, get_clock(), seconds(0.005), [this] { on_tick(); });
    status_timer_ =
        rclcpp::create_timer(this, get_clock(), seconds(0.1), [this] { publish_status(); });
    connected_timer_ =
        rclcpp::create_timer(this, get_clock(), seconds(0.5), [this] { publish_connected(); });
    last_mode_ = static_cast<uint8_t>(controller_.mode());
    RCLCPP_INFO(get_logger(), "simulated Teensy running; mode %s", mode_name(last_mode_).c_str());
  }

 private:
  // As teensy_bridge: "OK: ..." or "FAILED: ...".
  void report(bool ok, const std::string& text) {
    if (ok) {
      RCLCPP_INFO(get_logger(), "%s", text.c_str());
    } else {
      RCLCPP_WARN(get_logger(), "%s", text.c_str());
    }
    std_msgs::msg::String msg;
    msg.data = (ok ? "OK: " : "FAILED: ") + text;
    result_pub_->publish(msg);
  }

  void on_cmd_mode(const std_msgs::msg::UInt8& msg) {
    const hg::AckResult result = controller_.request_mode(msg.data);
    const bool applied = result == hg::AckResult::kOk || result == hg::AckResult::kNoChange;
    report(applied, "MODE " + mode_name(msg.data) + ": " + ack_result_name(result));
  }

  void on_cmd_vel(const geometry_msgs::msg::Twist& msg) {
    // The units of the CMD_VEL frame; the gait clamps to its limits.
    controller_.set_cmd_vel(to_int16(msg.linear.x * 1000.0), to_int16(msg.angular.z * 1000.0));
  }

  void on_tick() {
    const int64_t now_ns = get_clock()->now().nanoseconds();
    if (!started_ || now_ns + 1000000000 < next_tick_ns_) {
      // First tick, or the simulation clock went back (Gazebo reset).
      started_ = true;
      next_tick_ns_ = now_ns;
    }
    int ticks = 0;
    while (next_tick_ns_ <= now_ns && ticks < kMaxCatchUpTicks) {
      controller_.tick();
      next_tick_ns_ += kTickNs;
      ++ticks;
    }
    if (next_tick_ns_ <= now_ns) next_tick_ns_ = now_ns + kTickNs;
    if (ticks == 0) return;

    const uint8_t mode = static_cast<uint8_t>(controller_.mode());
    if (mode != last_mode_) {
      RCLCPP_INFO(get_logger(), "mode %s -> %s", mode_name(last_mode_).c_str(),
                  mode_name(mode).c_str());
      last_mode_ = mode;
    }
    publish_commands();
  }

  void publish_commands() {
    const hg::RobotPose& pose = controller_.commanded();
    std_msgs::msg::Float64MultiArray command;
    command.data.reserve(kJointNames.size());
    for (int leg = 0; leg < hg::kNumLegs; ++leg) {
      command.data.push_back(pose.legs[leg].hip_deg * kDegToRad);
      command.data.push_back(pose.legs[leg].knee_deg * kDegToRad);
    }
    command_pub_->publish(command);

    // /joint_targets at 50 Hz, like teensy_bridge.
    if (++targets_divider_ < 4) return;
    targets_divider_ = 0;
    sensor_msgs::msg::JointState targets;
    targets.header.stamp = get_clock()->now();
    targets.name.assign(kJointNames.begin(), kJointNames.end());
    targets.position = command.data;
    targets_pub_->publish(targets);
  }

  void publish_status() {
    std_msgs::msg::UInt8 mode;
    mode.data = static_cast<uint8_t>(controller_.mode());
    mode_pub_->publish(mode);
    std_msgs::msg::UInt16 faults;
    faults.data = controller_.fault_bits();
    faults_pub_->publish(faults);
  }

  void publish_connected() {
    std_msgs::msg::Bool connected;
    connected.data = true;
    connected_pub_->publish(connected);
  }

  hg::sim::SimController controller_;
  bool started_ = false;
  int64_t next_tick_ns_ = 0;
  uint8_t last_mode_ = 0;
  int targets_divider_ = 0;

  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr mode_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt16>::SharedPtr faults_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr connected_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr result_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr targets_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr command_pub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr mode_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<hg_msgs::msg::ServoCommand>::SharedPtr servo_sub_;
  rclcpp::TimerBase::SharedPtr tick_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;
  rclcpp::TimerBase::SharedPtr connected_timer_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimTeensy>());
  rclcpp::shutdown();
  return 0;
}
