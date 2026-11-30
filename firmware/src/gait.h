// SPDX-License-Identifier: Apache-2.0
//
// Static crawl gait (HIGH RISK: gait math). Plain C++, no Arduino dependencies and no
// allocation; host-checked by firmware/test_host/test_gait.cpp. Described in docs/gait.md.
//
// One leg swings at a time, in the order RL, FL, RR, FR, each inside its own quarter of the
// cycle. step() advances the gait by one 5 ms control tick and produces the joint angles of
// all four legs. Everything is computed in the "travel frame": the frame of the level body
// without its shift and roll, moving over the ground with the commanded velocity.
//   - Stance: the foot moves back under the hip at the speed of the body at that leg,
//     vx - wz * y, so it stays planted on the ground. The legs only move in their own plane, so
//     a turn is made by different step lengths left and right.
//   - Swing: a Bezier curve from where the foot is to the landing point, lifted over the ground.
//   - Before a swing the body moves along x away from that leg and rolls to raise its side.
//   - A zero command lets every leg step back to its default position; the gait is then idle.

#ifndef HG_FIRMWARE_GAIT_H_
#define HG_FIRMWARE_GAIT_H_

#include <cstdint>

#include "kinematics.h"

namespace hg {

// --- Parameters --------------------------------------------------------------------------------

constexpr float kGaitTickS = 0.005f;     // step() is one 200 Hz control tick.
constexpr float kGaitPeriodS = 2.0f;     // Default cycle time T.
constexpr float kGaitPeriodMinS = 1.6f;  // T is shortened down to this for long steps.
constexpr float kGaitPeriodMaxS = 3.0f;
constexpr float kGaitDuty = 0.80f;          // Stance share of the cycle: swing = 0.2 T.
constexpr float kSwingHeightMm = 45.0f;     // Height of the swing curve's control points.
constexpr float kSwingOvershootMm = 10.0f;  // Control points behind lift-off, beyond touchdown.
// Share of uniform speed at which the foot leaves and meets the ground; the rest of the swing
// phase is eased. Keeps the joints under kWalkSpeedLimitDegS (see swing_progress()).
constexpr float kSwingEase = 0.3f;
constexpr float kMaxStepMm = 80.0f;  // Longest step over the ground per cycle.
constexpr float kMaxYawPerCycleRad = 0.4f;
// A stance foot is never further than this from its default position: the body waits instead.
constexpr float kFootRangeMm = kMaxStepMm / 2.0f;
constexpr float kMinSwingMm = 1.0f;  // A leg this close to its landing point stays down.

constexpr float kBodyShiftMm = 15.0f;     // Along x, away from the swinging leg.
constexpr float kBodyRollDeg = 3.0f;      // Raising the swinging side.
constexpr float kBodyShiftTimeS = 0.15f;  // Before lift-off, and after touchdown.

// Command limits.
constexpr float kMaxVxForwardMmS = 80.0f;
constexpr float kMaxVxBackMmS = 50.0f;
constexpr float kMaxWzRadS = 0.25f;

// Joint speed limit while walking, instead of the posture speed limit (joint_control.h).
constexpr float kWalkSpeedLimitDegS = 300.0f;

// --- Geometry helpers --------------------------------------------------------------------------

inline bool is_left(Leg leg) { return leg == Leg::kFrontLeft || leg == Leg::kRearLeft; }
inline float hip_x_mm(Leg leg) { return is_front(leg) ? kHipXMm : -kHipXMm; }
inline float hip_y_mm(Leg leg) { return is_left(leg) ? kHipYMm : -kHipYMm; }

// Swing order: quarter 0..3 of the cycle.
constexpr Leg kSwingOrder[kNumLegs] = {Leg::kRearLeft, Leg::kFrontLeft, Leg::kRearRight,
                                       Leg::kFrontRight};

// --- Pure trajectory functions -----------------------------------------------------------------

// Bezier parameter for a swing that is `time_fraction` (0..1) through its time. Not uniform:
// with a uniform parameter the knee would need over 400 deg/s at lift-off and touchdown.
float swing_progress(float time_fraction);

struct SwingPoint {
  float x_mm = 0.0f;     // Along the leg plane, relative to the foot's default position.
  float lift_mm = 0.0f;  // Above the ground.
};

// Foot position on the swing curve from `from_mm` (lift-off) to `to_mm` (touchdown). Degree-4
// Bezier curve with these control points: lift-off; kSwingOvershootMm behind lift-off at
// `height_mm`; midpoint at `height_mm`; kSwingOvershootMm beyond touchdown at `height_mm`;
// touchdown. The curve's own apex is 0.875 * height_mm.
SwingPoint swing_point(float from_mm, float to_mm, float height_mm, float time_fraction);

// Where the body is relative to the travel frame.
struct BodyOffset {
  float shift_x_mm = 0.0f;              // Forward.
  float roll_deg = 0.0f;                // Positive raises the left side.
  float height_mm = kStandHipHeightMm;  // Hip axes above the ground, at the body centre.
};

// Foot target in the leg plane of `leg` (kinematics.h) for a foot `foot_x_mm` ahead of its
// default position (on the ground below the hip of the unshifted, level body) and `lift_mm`
// above the ground.
FootPosition leg_plane_target(Leg leg, float foot_x_mm, float lift_mm, const BodyOffset& body);

// Cycle time for a command: `nominal_s`, shortened down to kGaitPeriodMinS while a step would
// be longer than kMaxStepMm or the yaw per cycle more than kMaxYawPerCycleRad.
float gait_period(float vx_mm_s, float wz_rad_s, float nominal_s);

// Factor (0..1) that scales a command so that, with cycle time `period_s`, no step is longer
// than kMaxStepMm and the yaw per cycle is at most kMaxYawPerCycleRad.
float gait_velocity_scale(float vx_mm_s, float wz_rad_s, float period_s);

// Height and pitch that put the feet of a posture on the ground (for the model on the Pi; the
// left legs decide). Pitch is positive nose-down.
struct GroundPose {
  float height_mm = 0.0f;  // Body centre (hip axis level) above the ground.
  float pitch_deg = 0.0f;
};
GroundPose body_on_ground(const RobotPose& pose);

// --- The gait ----------------------------------------------------------------------------------

class Gait {
 public:
  Gait() { reset(); }

  // Feet at their default positions, level body, idle. The travelled distance is kept.
  void reset();

  // Body velocity command: forward speed and yaw rate. Clamped to the command limits.
  void set_command(float vx_mm_s, float wz_rad_s);
  // Nominal cycle time, clamped to kGaitPeriodMinS..kGaitPeriodMaxS. Default kGaitPeriodS.
  void set_period(float period_s);

  // Advances the gait by one control tick (kGaitTickS).
  void step();

  // True while nothing moves: zero command, every foot down at its default position, body
  // level and unshifted. The pose is then the STAND pose.
  bool idle() const { return !active_; }

  const RobotPose& pose() const { return pose_; }
  uint8_t ik_status() const { return ik_status_; }  // OR of leg_ik() status bits, this tick.
  float phase() const { return phase_; }            // 0..1 within the cycle.
  float period_s() const { return period_s_; }
  const BodyOffset& body() const { return body_; }

  // Body velocity in use this tick (after all limits), and the travel frame's pose over the
  // ground: the commanded motion integrated since boot. Not a measurement.
  float vx_mm_s() const { return vx_mm_s_; }
  float wz_rad_s() const { return wz_rad_s_; }
  float travel_x_mm() const { return travel_x_mm_; }
  float travel_y_mm() const { return travel_y_mm_; }
  float yaw_rad() const { return yaw_rad_; }

  // Per leg, for checks and the model.
  float foot_x_mm(Leg leg) const { return legs_[static_cast<int>(leg)].foot_x_mm; }
  float lift_mm(Leg leg) const { return legs_[static_cast<int>(leg)].lift_mm; }
  bool swinging(Leg leg) const { return legs_[static_cast<int>(leg)].state == LegState::kSwing; }

 private:
  enum class LegState : uint8_t {
    kStance,    // On the ground, moving back with the body.
    kPreSwing,  // On the ground; the body is shifting for this leg's swing.
    kSwing,     // In the air.
  };
  struct LegData {
    LegState state = LegState::kStance;
    float foot_x_mm = 0.0f;  // Ahead of the default position, in the travel frame.
    float lift_mm = 0.0f;
    float from_mm = 0.0f;  // Swing: lift-off and touchdown positions.
    float to_mm = 0.0f;
    float shift_weight = 0.0f;  // 0..1: this leg's share of the body shift.
  };

  void update_pose();

  LegData legs_[kNumLegs];
  bool active_ = false;
  float cmd_vx_mm_s_ = 0.0f;
  float cmd_wz_rad_s_ = 0.0f;
  float nominal_period_s_ = kGaitPeriodS;
  float period_s_ = kGaitPeriodS;
  float phase_ = 0.0f;
  int roll_side_ = 0;       // +1: raise the left side, -1: the right side, 0: level.
  float roll_left_ = 0.0f;  // 0..1 shares of the roll.
  float roll_right_ = 0.0f;
  BodyOffset body_;

  float vx_mm_s_ = 0.0f;
  float wz_rad_s_ = 0.0f;
  float travel_x_mm_ = 0.0f;
  float travel_y_mm_ = 0.0f;
  float yaw_rad_ = 0.0f;

  RobotPose pose_;
  uint8_t ik_status_ = 0;
};

}  // namespace hg

#endif  // HG_FIRMWARE_GAIT_H_
