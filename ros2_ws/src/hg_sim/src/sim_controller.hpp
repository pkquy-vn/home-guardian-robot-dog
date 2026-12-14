// SPDX-License-Identifier: Apache-2.0
//
// The Teensy's control loop for the simulation, in plain C++ (no ROS).
//
// It runs the firmware's own posture state machine (posture.h), joint motion (joint_motion.h)
// and crawl gait (gait.h), compiled unchanged from firmware/src, in the same order as
// firmware/src/main.cpp: on every 5 ms tick posture.tick(), then the gait while WALK is held,
// then joint_motion.update(). MODE requests and leaving WALK are handled as in main.cpp's
// handle_mode() and run_gait().
//
// What is not simulated: the servos and joint_control.h (torque rules, per-joint rate limits,
// servo faults), calibration, and the serial link. The simulation is its own Teensy, so it
// counts as a healthy heartbeat on every tick and HEARTBEAT_LOST never latches. TORQUE_OFF and
// LIE hold the last commanded angles instead of going limp.

#ifndef HG_SIM_SIM_CONTROLLER_HPP_
#define HG_SIM_SIM_CONTROLLER_HPP_

#include <cstdint>

#include "gait.h"
#include "joint_motion.h"
#include "kinematics.h"
#include "posture.h"

namespace hg {
namespace sim {

constexpr uint32_t kTickMs = 5;             // 200 Hz, as on the Teensy.
constexpr uint32_t kCmdVelTimeoutMs = 500;  // As in main.cpp: an older command counts as zero.

class SimController {
 public:
  SimController();

  // A MODE request. Returns the ACK result the Teensy would send (protocol.h AckResult).
  AckResult request_mode(uint8_t mode);
  // A velocity command, as the Teensy receives it: forward speed in mm/s, yaw rate in mrad/s.
  void set_cmd_vel(int16_t vx_mm_s, int16_t wz_mrad_s);
  // One control tick. Advances the simulated millisecond clock by kTickMs.
  void tick();

  uint32_t now_ms() const { return now_ms_; }
  Mode mode() const { return posture_.reported_mode(); }
  uint16_t fault_bits() const { return posture_.fault_bits(); }
  bool walking() const { return walking_; }
  float gait_phase() const { return gait_.phase(); }
  // The joint angles the servos would be driven to, in degrees, in JOINT_STATE order.
  const RobotPose& commanded() const { return joint_motion_.commanded(); }

 private:
  bool walk_is_held() const;
  void run_gait();

  PostureStateMachine posture_;
  JointMotion joint_motion_;
  Gait gait_;
  uint32_t now_ms_ = 0;
  bool walking_ = false;
  bool walk_leave_pending_ = false;
  bool cmd_vel_seen_ = false;
  uint32_t last_cmd_vel_ms_ = 0;
  int16_t cmd_vx_mm_s_ = 0;
  int16_t cmd_wz_mrad_s_ = 0;
};

}  // namespace sim
}  // namespace hg

#endif  // HG_SIM_SIM_CONTROLLER_HPP_
