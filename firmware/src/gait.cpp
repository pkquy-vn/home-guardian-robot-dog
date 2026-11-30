// SPDX-License-Identifier: Apache-2.0
//
// Static crawl gait. Behaviour: gait.h and docs/gait.md.

#include "gait.h"

#include <cmath>

namespace hg {

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kRadPerDeg = kPi / 180.0f;
constexpr float kDegPerRad = 180.0f / kPi;

constexpr float kSwingFraction = 1.0f - kGaitDuty;                 // Of the cycle: 0.2.
constexpr float kSwingMargin = (0.25f - kSwingFraction) / 2.0f;    // Swing centred in its quarter.
constexpr float kShiftRatePerTick = kGaitTickS / kBodyShiftTimeS;  // Body shift and roll ramps.

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

float move_toward(float value, float target, float max_step) {
  if (target > value + max_step) return value + max_step;
  if (target < value - max_step) return value - max_step;
  return target;
}

// Fractional part, for phase differences: result in [0, 1).
float wrap01(float p) { return p - std::floor(p); }

// Speed of the body over the ground at a leg: what a stance foot moves back with.
float leg_speed(Leg leg, float vx_mm_s, float wz_rad_s) {
  return vx_mm_s - wz_rad_s * hip_y_mm(leg);
}

// The faster of the two sides.
float fastest_leg_speed(float vx_mm_s, float wz_rad_s) {
  const float left = std::fabs(vx_mm_s - wz_rad_s * kHipYMm);
  const float right = std::fabs(vx_mm_s + wz_rad_s * kHipYMm);
  return left > right ? left : right;
}

}  // namespace

// ---------------------------------------------------------------------------------------------
// Pure trajectory functions
// ---------------------------------------------------------------------------------------------

float swing_progress(float time_fraction) {
  const float t = clampf(time_fraction, 0.0f, 1.0f);
  const float eased = t * t * (3.0f - 2.0f * t);
  return kSwingEase * t + (1.0f - kSwingEase) * eased;
}

SwingPoint swing_point(float from_mm, float to_mm, float height_mm, float time_fraction) {
  const float u = swing_progress(time_fraction);
  const float v = 1.0f - u;
  const float direction = to_mm >= from_mm ? 1.0f : -1.0f;
  const float behind = from_mm - direction * kSwingOvershootMm;
  const float beyond = to_mm + direction * kSwingOvershootMm;
  const float middle = 0.5f * (from_mm + to_mm);
  // Bernstein polynomials of degree 4.
  const float b0 = v * v * v * v;
  const float b1 = 4.0f * u * v * v * v;
  const float b2 = 6.0f * u * u * v * v;
  const float b3 = 4.0f * u * u * u * v;
  const float b4 = u * u * u * u;
  SwingPoint point;
  point.x_mm = b0 * from_mm + b1 * behind + b2 * middle + b3 * beyond + b4 * to_mm;
  point.lift_mm = (b1 + b2 + b3) * height_mm;
  return point;
}

FootPosition leg_plane_target(Leg leg, float foot_x_mm, float lift_mm, const BodyOffset& body) {
  // The leg plane is rolled with the body. The hip is hip_y * sin(roll) higher than the body
  // centre, and the foot is reached along the rolled plane.
  const float roll = body.roll_deg * kRadPerDeg;
  const float hip_above_foot = body.height_mm + hip_y_mm(leg) * std::sin(roll) - lift_mm;
  FootPosition target;
  target.x_mm = foot_x_mm - body.shift_x_mm;
  target.z_mm = -hip_above_foot / std::cos(roll);
  return target;
}

float gait_period(float vx_mm_s, float wz_rad_s, float nominal_s) {
  float period = clampf(nominal_s, kGaitPeriodMinS, kGaitPeriodMaxS);
  const float speed = fastest_leg_speed(vx_mm_s, wz_rad_s);
  if (speed * period > kMaxStepMm) period = kMaxStepMm / speed;
  const float yaw_rate = std::fabs(wz_rad_s);
  if (yaw_rate * period > kMaxYawPerCycleRad) period = kMaxYawPerCycleRad / yaw_rate;
  return period < kGaitPeriodMinS ? kGaitPeriodMinS : period;
}

float gait_velocity_scale(float vx_mm_s, float wz_rad_s, float period_s) {
  float scale = 1.0f;
  const float step = fastest_leg_speed(vx_mm_s, wz_rad_s) * period_s;
  if (step > kMaxStepMm) scale = kMaxStepMm / step;
  const float yaw = std::fabs(wz_rad_s) * period_s * scale;
  if (yaw > kMaxYawPerCycleRad) scale *= kMaxYawPerCycleRad / yaw;
  return scale;
}

GroundPose body_on_ground(const RobotPose& pose) {
  // Feet of the front-left and rear-left legs in the body's x-z plane.
  const FootPosition front = leg_fk(pose.legs[static_cast<int>(Leg::kFrontLeft)]);
  const FootPosition rear = leg_fk(pose.legs[static_cast<int>(Leg::kRearLeft)]);
  const float front_x = kHipXMm + front.x_mm;
  const float rear_x = -kHipXMm + rear.x_mm;
  // Pitch that makes the line through both feet level; then the height of the body centre.
  const float pitch = std::atan2(front.z_mm - rear.z_mm, front_x - rear_x);
  GroundPose ground;
  ground.pitch_deg = pitch * kDegPerRad;
  ground.height_mm = front_x * std::sin(pitch) - front.z_mm * std::cos(pitch);
  return ground;
}

// ---------------------------------------------------------------------------------------------
// The gait
// ---------------------------------------------------------------------------------------------

void Gait::reset() {
  for (LegData& leg : legs_) leg = LegData();
  active_ = false;
  cmd_vx_mm_s_ = 0.0f;
  cmd_wz_rad_s_ = 0.0f;
  period_s_ = nominal_period_s_;
  phase_ = 0.0f;
  roll_side_ = 0;
  roll_left_ = 0.0f;
  roll_right_ = 0.0f;
  body_ = BodyOffset();
  vx_mm_s_ = 0.0f;
  wz_rad_s_ = 0.0f;
  update_pose();
}

void Gait::set_command(float vx_mm_s, float wz_rad_s) {
  if (!(vx_mm_s == vx_mm_s)) vx_mm_s = 0.0f;  // NaN
  if (!(wz_rad_s == wz_rad_s)) wz_rad_s = 0.0f;
  cmd_vx_mm_s_ = clampf(vx_mm_s, -kMaxVxBackMmS, kMaxVxForwardMmS);
  cmd_wz_rad_s_ = clampf(wz_rad_s, -kMaxWzRadS, kMaxWzRadS);
}

void Gait::set_period(float period_s) {
  if (period_s >= kGaitPeriodMinS && period_s <= kGaitPeriodMaxS) nominal_period_s_ = period_s;
}

void Gait::update_pose() {
  ik_status_ = 0;
  for (int i = 0; i < kNumLegs; ++i) {
    const Leg leg = static_cast<Leg>(i);
    const IkResult ik = leg_ik(leg_plane_target(leg, legs_[i].foot_x_mm, legs_[i].lift_mm, body_));
    pose_.legs[i] = ik.angles;  // Always inside the joint limits (leg_ik clamps).
    ik_status_ |= ik.status;
  }
}

void Gait::step() {
  const bool commanded = cmd_vx_mm_s_ != 0.0f || cmd_wz_rad_s_ != 0.0f;
  if (!active_) {
    if (!commanded) return;  // Idle: the pose stays the default stance.
    active_ = true;
    period_s_ = gait_period(cmd_vx_mm_s_, cmd_wz_rad_s_, nominal_period_s_);
    // Start where the body begins to shift for the first leg, so its swing is fully prepared.
    phase_ = wrap01(kSwingMargin - kBodyShiftTimeS / period_s_);
  } else {
    phase_ += kGaitTickS / period_s_;
    if (phase_ >= 1.0f) {
      phase_ -= 1.0f;
      period_s_ = gait_period(cmd_vx_mm_s_, cmd_wz_rad_s_, nominal_period_s_);  // New cycle.
    }
  }

  // The body velocity wanted: the command within the step and yaw limits.
  const float limit = gait_velocity_scale(cmd_vx_mm_s_, cmd_wz_rad_s_, period_s_);
  const float want_vx = cmd_vx_mm_s_ * limit;
  const float want_wz = cmd_wz_rad_s_ * limit;

  // Leg states. Each leg has its own swing window in the cycle.
  for (int slot = 0; slot < kNumLegs; ++slot) {
    const Leg which = kSwingOrder[slot];
    LegData& leg = legs_[static_cast<int>(which)];
    const float lift_off = static_cast<float>(slot) * 0.25f + kSwingMargin;
    const bool in_window = phase_ >= lift_off && phase_ < lift_off + kSwingFraction;
    // Landing point: half of the coming stance travel ahead of the default position.
    const float speed = leg_speed(which, want_vx, want_wz);
    const float landing = clampf(0.5f * kGaitDuty * period_s_ * speed, -kFootRangeMm, kFootRangeMm);
    const bool off_target = std::fabs(landing - leg.foot_x_mm) > kMinSwingMm;

    if (leg.state == LegState::kStance && !in_window) {
      const float until_lift_off_s = wrap01(lift_off - phase_) * period_s_;
      if (until_lift_off_s <= kBodyShiftTimeS && (off_target || speed != 0.0f)) {
        leg.state = LegState::kPreSwing;
      }
    } else if (leg.state == LegState::kPreSwing && in_window) {
      if (off_target) {
        leg.state = LegState::kSwing;
        leg.from_mm = leg.foot_x_mm;
        leg.to_mm = landing;
      } else {
        leg.state = LegState::kStance;  // Nothing to do after all.
      }
    }

    if (leg.state == LegState::kSwing) {
      if (in_window) {
        const SwingPoint point = swing_point(leg.from_mm, leg.to_mm, kSwingHeightMm,
                                             (phase_ - lift_off) / kSwingFraction);
        leg.foot_x_mm = point.x_mm;
        leg.lift_mm = point.lift_mm;
      } else {
        leg.foot_x_mm = leg.to_mm;  // Touchdown, on the nominal ground plane.
        leg.lift_mm = 0.0f;
        leg.state = LegState::kStance;
      }
    }
  }

  // Body velocity for this tick. If a foot on the ground would leave its range, the whole body
  // slows down (or waits) instead, so all feet on the ground keep moving as one.
  float keep = 1.0f;
  for (int i = 0; i < kNumLegs; ++i) {
    const LegData& leg = legs_[i];
    if (leg.state == LegState::kSwing) continue;
    const float travel = leg_speed(static_cast<Leg>(i), want_vx, want_wz) * kGaitTickS;
    float room = 0.0f;
    if (travel > 0.0f && leg.foot_x_mm - travel < -kFootRangeMm) {
      room = leg.foot_x_mm + kFootRangeMm;
    } else if (travel < 0.0f && leg.foot_x_mm - travel > kFootRangeMm) {
      room = kFootRangeMm - leg.foot_x_mm;
    } else {
      continue;
    }
    const float share = room > 0.0f ? room / std::fabs(travel) : 0.0f;
    if (share < keep) keep = share;
  }
  vx_mm_s_ = want_vx * keep;
  wz_rad_s_ = want_wz * keep;
  for (int i = 0; i < kNumLegs; ++i) {
    if (legs_[i].state == LegState::kSwing) continue;
    legs_[i].foot_x_mm -= leg_speed(static_cast<Leg>(i), vx_mm_s_, wz_rad_s_) * kGaitTickS;
  }

  // The travel frame follows the same velocity.
  travel_x_mm_ += vx_mm_s_ * std::cos(yaw_rad_) * kGaitTickS;
  travel_y_mm_ += vx_mm_s_ * std::sin(yaw_rad_) * kGaitTickS;
  yaw_rad_ += wz_rad_s_ * kGaitTickS;
  if (yaw_rad_ > kPi) yaw_rad_ -= 2.0f * kPi;
  if (yaw_rad_ < -kPi) yaw_rad_ += 2.0f * kPi;

  // Body shift: away from each leg that is about to swing or swinging. Roll: raising the side
  // of the next leg to swing, held between the two swings of one side.
  int side = 0;
  float shift = 0.0f;
  for (int i = 0; i < kNumLegs; ++i) {
    const Leg which = static_cast<Leg>(i);
    LegData& leg = legs_[i];
    const bool preparing = leg.state == LegState::kPreSwing;
    const bool lifted = leg.state == LegState::kSwing;
    leg.shift_weight =
        move_toward(leg.shift_weight, preparing || lifted ? 1.0f : 0.0f, kShiftRatePerTick);
    shift += (is_front(which) ? -kBodyShiftMm : kBodyShiftMm) * leg.shift_weight;
    if (preparing || (lifted && side == 0)) side = is_left(which) ? 1 : -1;
  }
  if (side != 0) {
    roll_side_ = side;
  } else if (!commanded) {
    roll_side_ = 0;
  }
  roll_left_ = move_toward(roll_left_, roll_side_ > 0 ? 1.0f : 0.0f, kShiftRatePerTick);
  roll_right_ = move_toward(roll_right_, roll_side_ < 0 ? 1.0f : 0.0f, kShiftRatePerTick);
  body_.shift_x_mm = shift;
  body_.roll_deg = kBodyRollDeg * (roll_left_ - roll_right_);

  // Idle once a zero command has brought every foot back and the body is level again.
  if (!commanded) {
    bool settled = roll_left_ == 0.0f && roll_right_ == 0.0f;
    for (const LegData& leg : legs_) {
      settled = settled && leg.state == LegState::kStance && leg.shift_weight == 0.0f &&
                std::fabs(leg.foot_x_mm) <= kMinSwingMm;
    }
    if (settled) {
      active_ = false;
      vx_mm_s_ = 0.0f;
      wz_rad_s_ = 0.0f;
    }
  }

  update_pose();
}

}  // namespace hg
