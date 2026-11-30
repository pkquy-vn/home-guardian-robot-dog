// SPDX-License-Identifier: Apache-2.0
//
// Host check of the crawl gait (firmware/src/gait.h), using the real gait and IK code. For each
// command it runs the gait tick by tick from standstill, through several cycles, and to a stop,
// and checks on every tick that every foot target is reachable, inside the joint limits, and
// that no joint moves faster than the walking speed limit. No framework: a failing check prints
// its location and the program exits non-zero. Run with firmware/test_host/run_tests.sh.

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>

#include "gait.h"
#include "kinematics.h"

using hg::Gait;
using hg::Leg;
using hg::RobotPose;

namespace {

int g_checks = 0;
int g_failures = 0;
std::string g_context;

#define CHECK(cond)                                                                          \
  do {                                                                                       \
    ++g_checks;                                                                              \
    if (!(cond)) {                                                                           \
      if (++g_failures <= 20) {                                                              \
        std::printf("%s:%d: [%s] CHECK(%s) failed\n", __FILE__, __LINE__, g_context.c_str(), \
                    #cond);                                                                  \
      }                                                                                      \
    }                                                                                        \
  } while (0)

constexpr int kLegs = hg::kNumLegs;

struct Maxima {
  float hip_deg_s = 0.0f;
  float knee_deg_s = 0.0f;
  float reach_mm = 0.0f;
  float lift_mm = 0.0f;
};

// Runs one tick and checks everything that must hold on every tick.
void tick(Gait* gait, bool straight, Maxima* maxima) {
  const RobotPose before = gait->pose();
  float world_before[kLegs];
  bool down_before[kLegs];
  for (int i = 0; i < kLegs; ++i) {
    const Leg leg = static_cast<Leg>(i);
    world_before[i] = gait->travel_x_mm() + gait->foot_x_mm(leg);
    down_before[i] = !gait->swinging(leg);
  }

  gait->step();

  CHECK(gait->ik_status() == 0);  // Reachable and inside the joint limits, without clamping.
  int in_the_air = 0;
  for (int i = 0; i < kLegs; ++i) {
    const Leg leg = static_cast<Leg>(i);
    const hg::LegAngles& now = gait->pose().legs[i];
    CHECK(now.hip_deg >= hg::kHipMinDeg && now.hip_deg <= hg::kHipMaxDeg);
    CHECK(now.knee_deg >= hg::kKneeMinDeg && now.knee_deg <= hg::kKneeMaxDeg);

    const float hip_speed = std::fabs(now.hip_deg - before.legs[i].hip_deg) / hg::kGaitTickS;
    const float knee_speed = std::fabs(now.knee_deg - before.legs[i].knee_deg) / hg::kGaitTickS;
    CHECK(hip_speed < hg::kWalkSpeedLimitDegS);
    CHECK(knee_speed < hg::kWalkSpeedLimitDegS);
    if (hip_speed > maxima->hip_deg_s) maxima->hip_deg_s = hip_speed;
    if (knee_speed > maxima->knee_deg_s) maxima->knee_deg_s = knee_speed;

    const hg::FootPosition target =
        hg::leg_plane_target(leg, gait->foot_x_mm(leg), gait->lift_mm(leg), gait->body());
    const float reach = std::sqrt(target.x_mm * target.x_mm + target.z_mm * target.z_mm);
    CHECK(reach >= hg::kMinReachMm && reach <= hg::kMaxReachMm);
    if (reach > maxima->reach_mm) maxima->reach_mm = reach;

    if (gait->swinging(leg)) {
      ++in_the_air;
      CHECK(gait->lift_mm(leg) >= 0.0f && gait->lift_mm(leg) <= hg::kSwingHeightMm);
      if (gait->lift_mm(leg) > maxima->lift_mm) maxima->lift_mm = gait->lift_mm(leg);
    } else {
      CHECK(gait->lift_mm(leg) == 0.0f);  // On the nominal ground plane.
      CHECK(std::fabs(gait->foot_x_mm(leg)) <= hg::kFootRangeMm + 0.01f);
      // Walking straight, a foot that stays down does not slide over the ground.
      if (straight && down_before[i]) {
        const float world = gait->travel_x_mm() + gait->foot_x_mm(leg);
        CHECK(std::fabs(world - world_before[i]) < 0.02f);
      }
    }
  }
  CHECK(in_the_air <= 1);  // Static crawl: three feet on the ground at all times.
  CHECK(std::fabs(gait->body().shift_x_mm) <= hg::kBodyShiftMm + 0.01f);
  CHECK(std::fabs(gait->body().roll_deg) <= hg::kBodyRollDeg + 0.01f);
}

// Runs until the gait is idle with a zero command; returns the ticks it took.
int stop(Gait* gait, bool straight, Maxima* maxima) {
  gait->set_command(0.0f, 0.0f);
  int ticks = 0;
  while (!gait->idle() && ticks < 4000) {
    tick(gait, straight, maxima);
    ++ticks;
  }
  CHECK(gait->idle());
  RobotPose stand;
  hg::reference_pose(hg::Mode::kStand, &stand);
  for (int i = 0; i < kLegs; ++i) {
    const Leg leg = static_cast<Leg>(i);
    CHECK(std::fabs(gait->foot_x_mm(leg)) <= hg::kMinSwingMm);  // Feet at default positions.
    CHECK(std::fabs(gait->pose().legs[i].hip_deg - stand.legs[i].hip_deg) < 0.5f);
    CHECK(std::fabs(gait->pose().legs[i].knee_deg - stand.legs[i].knee_deg) < 0.5f);
  }
  CHECK(gait->body().shift_x_mm == 0.0f && gait->body().roll_deg == 0.0f);
  return ticks;
}

// One command from standstill: start, several full cycles, stop.
void run_command(const char* name, float vx_mm_s, float wz_rad_s, float nominal_period_s,
                 float expect_period_s, float expect_vx_mm_s) {
  g_context = name;
  Gait gait;
  gait.set_period(nominal_period_s);
  CHECK(gait.idle());
  const bool straight = wz_rad_s == 0.0f;
  Maxima maxima;

  gait.set_command(vx_mm_s, wz_rad_s);
  // The swing order, taken from the lift-offs of the second cycle on.
  int lift_offs = 0;
  bool order_ok = true;
  bool was_swinging[kLegs] = {};
  const int ticks = static_cast<int>(5.0f * hg::kGaitPeriodMaxS / hg::kGaitTickS);
  const float start_x = gait.travel_x_mm();
  float steady_vx_sum = 0.0f;
  int steady_ticks = 0;
  for (int t = 0; t < ticks; ++t) {
    tick(&gait, straight, &maxima);
    for (int i = 0; i < kLegs; ++i) {
      const bool swinging = gait.swinging(static_cast<Leg>(i));
      if (swinging && !was_swinging[i]) {
        if (static_cast<int>(hg::kSwingOrder[lift_offs % kLegs]) != i) order_ok = false;
        ++lift_offs;
      }
      was_swinging[i] = swinging;
    }
    if (t >= ticks / 2) {
      steady_vx_sum += gait.vx_mm_s();
      ++steady_ticks;
    }
  }
  CHECK(order_ok);        // RL, FL, RR, FR.
  CHECK(lift_offs >= 8);  // Every leg has stepped at least twice.
  CHECK(std::fabs(gait.period_s() - expect_period_s) < 1e-3f);
  const float steady_vx = steady_vx_sum / static_cast<float>(steady_ticks);
  CHECK(std::fabs(steady_vx - expect_vx_mm_s) < 0.05f);  // The body is never held back.
  const float travelled = gait.travel_x_mm() - start_x;

  const int stop_ticks = stop(&gait, straight, &maxima);
  std::printf(
      "%-22s T %.2f s  vx %6.1f mm/s  hip %5.1f  knee %5.1f deg/s  reach %5.1f mm  "
      "lift %4.1f mm  travelled %6.1f mm  stop %.2f s\n",
      name, static_cast<double>(expect_period_s), static_cast<double>(steady_vx),
      static_cast<double>(maxima.hip_deg_s), static_cast<double>(maxima.knee_deg_s),
      static_cast<double>(maxima.reach_mm), static_cast<double>(maxima.lift_mm),
      static_cast<double>(travelled),
      static_cast<double>(static_cast<float>(stop_ticks) * hg::kGaitTickS));
}

// Commands that change at awkward moments, including full reversals.
void run_changing_commands() {
  g_context = "changing commands";
  static const float kCommands[][2] = {
      {80.0f, 0.0f}, {-50.0f, 0.0f}, {80.0f, 0.25f},  {0.0f, -0.25f},   {-50.0f, 0.25f},
      {0.0f, 0.0f},  {30.0f, -0.1f}, {80.0f, -0.25f}, {-50.0f, -0.25f}, {10.0f, 0.0f},
  };
  Gait gait;
  Maxima maxima;
  int index = 0;
  for (int t = 0; t < 40000; ++t) {
    if (t % 137 == 0) {  // Every 0.685 s: not in step with the cycle.
      gait.set_command(kCommands[index][0], kCommands[index][1]);
      index = (index + 1) % static_cast<int>(sizeof(kCommands) / sizeof(kCommands[0]));
    }
    tick(&gait, false, &maxima);
  }
  stop(&gait, false, &maxima);
  std::printf("%-22s hip %5.1f  knee %5.1f deg/s  reach %5.1f mm\n", "changing commands",
              static_cast<double>(maxima.hip_deg_s), static_cast<double>(maxima.knee_deg_s),
              static_cast<double>(maxima.reach_mm));
}

void test_pure_functions() {
  g_context = "pure functions";
  // Swing curve: starts at lift-off, ends at touchdown, both on the ground.
  const hg::SwingPoint start = hg::swing_point(-32.0f, 32.0f, hg::kSwingHeightMm, 0.0f);
  const hg::SwingPoint mid = hg::swing_point(-32.0f, 32.0f, hg::kSwingHeightMm, 0.5f);
  const hg::SwingPoint end = hg::swing_point(-32.0f, 32.0f, hg::kSwingHeightMm, 1.0f);
  CHECK(std::fabs(start.x_mm + 32.0f) < 1e-4f && std::fabs(start.lift_mm) < 1e-4f);
  CHECK(std::fabs(end.x_mm - 32.0f) < 1e-4f && std::fabs(end.lift_mm) < 1e-4f);
  CHECK(std::fabs(mid.x_mm) < 1e-4f &&
        std::fabs(mid.lift_mm - 0.875f * hg::kSwingHeightMm) < 1e-3f);
  // Cycle time and velocity scale: 80 mm/s is too fast even at the shortest cycle.
  CHECK(std::fabs(hg::gait_period(40.0f, 0.0f, 2.0f) - 2.0f) < 1e-6f);
  CHECK(std::fabs(hg::gait_period(80.0f, 0.0f, 2.0f) - 1.6f) < 1e-6f);
  CHECK(std::fabs(hg::gait_velocity_scale(80.0f, 0.0f, 1.6f) - 0.625f) < 1e-6f);
  CHECK(std::fabs(hg::gait_period(0.0f, 0.25f, 2.0f) - 1.6f) < 1e-6f);  // Yaw per cycle 0.4.
  // Postures on the ground: height and pitch of the reference poses.
  RobotPose pose;
  hg::reference_pose(hg::Mode::kStand, &pose);
  CHECK(std::fabs(hg::body_on_ground(pose).height_mm - hg::kStandHipHeightMm) < 0.01f);
  CHECK(std::fabs(hg::body_on_ground(pose).pitch_deg) < 0.01f);
  hg::reference_pose(hg::Mode::kLie, &pose);
  CHECK(std::fabs(hg::body_on_ground(pose).height_mm - hg::kLieHipHeightMm) < 0.01f);
  hg::reference_pose(hg::Mode::kSit, &pose);
  CHECK(std::fabs(hg::body_on_ground(pose).pitch_deg + hg::kSitPitchDeg) < 0.01f);  // Nose up.
  // Idle gait pose is the STAND pose.
  Gait gait;
  hg::reference_pose(hg::Mode::kStand, &pose);
  for (int i = 0; i < kLegs; ++i) {
    CHECK(gait.pose().legs[i].hip_deg == pose.legs[i].hip_deg);
    CHECK(gait.pose().legs[i].knee_deg == pose.legs[i].knee_deg);
  }
}

}  // namespace

int main() {
  test_pure_functions();
  //          name                    vx     wz      T    expected T, expected vx
  run_command("default 40 mm/s", 40.0f, 0.0f, 2.0f, 2.0f, 40.0f);
  run_command("default 30, 0.10", 30.0f, 0.10f, 2.0f, 2.0f, 30.0f);
  run_command("max forward 80", 80.0f, 0.0f, 2.0f, 1.6f, 50.0f);
  run_command("max back -50", -50.0f, 0.0f, 2.0f, 1.6f, -50.0f);
  run_command("max turn left", 0.0f, 0.25f, 2.0f, 1.6f, 0.0f);
  run_command("max turn right", 0.0f, -0.25f, 2.0f, 1.6f, 0.0f);
  run_command("max forward left", 80.0f, 0.25f, 2.0f, 1.6f, 80.0f * 80.0f / (1.6f * 103.75f));
  run_command("max forward right", 80.0f, -0.25f, 2.0f, 1.6f, 80.0f * 80.0f / (1.6f * 103.75f));
  run_command("max back left", -50.0f, 0.25f, 2.0f, 1.6f, -50.0f * 80.0f / (1.6f * 73.75f));
  run_command("max back right", -50.0f, -0.25f, 2.0f, 1.6f, -50.0f * 80.0f / (1.6f * 73.75f));
  run_command("slow cycle T 3.0", 20.0f, 0.0f, 3.0f, 3.0f, 20.0f);
  run_changing_commands();
  std::printf("gait check: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
