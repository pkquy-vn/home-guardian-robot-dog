// SPDX-License-Identifier: Apache-2.0
//
// The Teensy's control loop for the simulation. Behaviour: sim_controller.hpp. The logic
// follows firmware/src/main.cpp (handle_mode, run_gait, the control tick) without the servos.

#include "sim_controller.hpp"

namespace hg {
namespace sim {

namespace {

AckResult ack_for(RequestResult result) {
  switch (result) {
    case RequestResult::kAccepted:
      return AckResult::kOk;
    case RequestResult::kNoChange:
      return AckResult::kNoChange;
    case RequestResult::kRejectedInvalid:
      return AckResult::kBadRequest;
    case RequestResult::kRejectedFault:
      return AckResult::kFaultLatched;
    case RequestResult::kRejectedBusy:
      return AckResult::kBusy;
    case RequestResult::kRejectedIllegal:
      return AckResult::kNotAllowed;
  }
  return AckResult::kBadRequest;
}

}  // namespace

SimController::SimController() {
  joint_motion_.init(posture_.reported_mode());  // Boot pose: LIE.
  posture_.on_heartbeat(now_ms_);                // The simulated link is up from the start.
}

AckResult SimController::request_mode(uint8_t mode) {
  if (mode == static_cast<uint8_t>(Mode::kWalk)) {
    walk_leave_pending_ = false;  // Asking for WALK again cancels a stop in progress.
  }
  // Leaving WALK: accepted now, carried out by the tick once the gait has brought every foot
  // down at its default position.
  if (mode == static_cast<uint8_t>(Mode::kStand) && walking_ && !gait_.idle()) {
    walk_leave_pending_ = true;
    return AckResult::kOk;
  }
  return ack_for(posture_.request_mode(mode, now_ms_));
}

void SimController::set_cmd_vel(int16_t vx_mm_s, int16_t wz_mrad_s) {
  cmd_vx_mm_s_ = vx_mm_s;
  cmd_wz_mrad_s_ = wz_mrad_s;
  last_cmd_vel_ms_ = now_ms_;
  cmd_vel_seen_ = true;
}

bool SimController::walk_is_held() const {
  return posture_.reported_mode() == Mode::kWalk && !posture_.in_transition();
}

void SimController::run_gait() {
  const bool was_walking = walking_;
  walking_ = walk_is_held();
  if (!walking_) {
    walk_leave_pending_ = false;
    return;
  }
  if (!was_walking) gait_.reset();  // Feet at their default positions: the STAND pose.

  const bool fresh = cmd_vel_seen_ && now_ms_ - last_cmd_vel_ms_ < kCmdVelTimeoutMs;
  if (fresh && !walk_leave_pending_) {
    gait_.set_command(static_cast<float>(cmd_vx_mm_s_),
                      static_cast<float>(cmd_wz_mrad_s_) * 0.001f);
  } else {
    gait_.set_command(0.0f, 0.0f);  // The feet step back to their default positions.
  }
  gait_.step();

  if (walk_leave_pending_ && gait_.idle()) {
    // The stop is complete: now carry out the STAND that was requested.
    walk_leave_pending_ = false;
    posture_.request_mode(static_cast<uint8_t>(Mode::kStand), now_ms_);
    walking_ = walk_is_held();
  }
}

void SimController::tick() {
  now_ms_ += kTickMs;
  posture_.on_heartbeat(now_ms_);
  posture_.tick(now_ms_);
  run_gait();
  joint_motion_.update(posture_, now_ms_, walking_ ? &gait_.pose() : nullptr);
  posture_.set_external_faults(0, now_ms_);  // No servos, so no servo faults.
}

}  // namespace sim
}  // namespace hg
