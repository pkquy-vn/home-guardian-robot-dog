// SPDX-License-Identifier: Apache-2.0
//
// Prints, for check_twin.py, what the firmware says about a set of poses: the joint limits, and
// for LIE, SIT, STAND and two mid-swing gait poses the joint angles of every leg and where its
// forward kinematics puts the foot in the body frame (base_link), in mm.
//
//   limits <hip min> <hip max> <knee min> <knee max>            (deg)
//   pose <name> <leg> <hip deg> <knee deg> <foot x> <foot y> <foot z>

#include <cstdio>

#include "gait.h"
#include "kinematics.h"

namespace {

const char* const kLegNames[hg::kNumLegs] = {"fl", "fr", "rl", "rr"};

void print_pose(const char* name, const hg::RobotPose& pose) {
  for (int i = 0; i < hg::kNumLegs; ++i) {
    const hg::Leg leg = static_cast<hg::Leg>(i);
    const hg::FootPosition foot = hg::leg_fk(pose.legs[i]);
    std::printf("pose %s %s %.6f %.6f %.4f %.4f %.4f\n", name, kLegNames[i],
                static_cast<double>(pose.legs[i].hip_deg),
                static_cast<double>(pose.legs[i].knee_deg),
                static_cast<double>(hg::hip_x_mm(leg) + foot.x_mm),
                static_cast<double>(hg::hip_y_mm(leg)), static_cast<double>(foot.z_mm));
  }
}

// The gait pose in the middle of the swing of the leg in `slot` of the swing order, in the
// third cycle at the default speed.
void print_mid_swing(const char* name, int slot) {
  hg::Gait gait;
  gait.set_command(40.0f, 0.0f);
  const hg::Leg leg = hg::kSwingOrder[slot];
  const float middle = static_cast<float>(slot) * 0.25f + 0.125f;
  for (int tick = 0; tick < 4000; ++tick) {
    gait.step();
    if (tick > 1000 && gait.swinging(leg) && gait.phase() >= middle) break;
  }
  print_pose(name, gait.pose());
}

}  // namespace

int main() {
  std::printf("limits %.4f %.4f %.4f %.4f\n", static_cast<double>(hg::kHipMinDeg),
              static_cast<double>(hg::kHipMaxDeg), static_cast<double>(hg::kKneeMinDeg),
              static_cast<double>(hg::kKneeMaxDeg));
  hg::RobotPose pose;
  hg::reference_pose(hg::Mode::kLie, &pose);
  print_pose("lie", pose);
  hg::reference_pose(hg::Mode::kSit, &pose);
  print_pose("sit", pose);
  hg::reference_pose(hg::Mode::kStand, &pose);
  print_pose("stand", pose);
  print_mid_swing("mid-swing-fl", 1);
  print_mid_swing("mid-swing-rr", 2);
  return 0;
}
