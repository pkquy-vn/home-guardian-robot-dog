// SPDX-License-Identifier: Apache-2.0
//
// Host check of the servo reply path and of the safety input filter, with the real ServoBus,
// ServoManager and JointController code and a scripted serial port in place of the Teensy's.
//
// Part 1, reply path: realistic byte sequences on the half-duplex line (echo of the request, a
// late reply to the previous request, a reply from another servo, a truncated reply, the echo
// of a sync write before a read reply). Only the reply to the request may be accepted, and its
// temperature, current and position must decode correctly.
//
// Part 2, filter: a single bad temperature reading (27, 120, 27) must not latch a fault; a real,
// sustained rise must latch SERVO_HOT at 65 deg C and SERVO_OVERHEAT at 70 deg C.
//
// No framework: a failing check prints its location and the program exits non-zero. Run with
// firmware/test_host/run_tests.sh.

#include <Arduino.h>

#include <cstdint>
#include <cstdio>
#include <deque>
#include <string>
#include <vector>

#include "joint_control.h"
#include "kinematics.h"
#include "posture.h"
#include "servo_bus.h"
#include "servo_manager.h"
#include "servo_registers.h"

namespace {

int g_checks = 0;
int g_failures = 0;
std::string g_context;

#define CHECK(cond)                                                                                \
  do {                                                                                             \
    ++g_checks;                                                                                    \
    if (!(cond)) {                                                                                 \
      ++g_failures;                                                                                \
      std::printf("%s:%d: [%s] CHECK(%s) failed\n", __FILE__, __LINE__, g_context.c_str(), #cond); \
    }                                                                                              \
  } while (0)

using Bytes = std::vector<uint8_t>;
using hg::ServoBus;

constexpr uint32_t kByteUs = 10;  // 1 Mbps, 10 bits per byte.

// What one servo holds in registers 40..70.
struct Registers {
  uint8_t torque = 0;
  int16_t goal = 2047;
  int16_t position = 2047;
  int16_t speed = 0;
  int16_t load = 0;
  uint8_t voltage = 120;     // 12.0 V
  uint8_t temperature = 27;  // deg C
  int16_t current = 0;
};

uint16_t sign15(int16_t v) {
  return v >= 0 ? static_cast<uint16_t>(v) : static_cast<uint16_t>(0x8000 | (-v));
}

// The 31 bytes a servo returns for a read of registers 40..70.
Bytes poll_block(const Registers& r) {
  Bytes b(hg::sts::kPollLength, 0);
  const auto put16 = [&b](size_t reg, uint16_t v) {
    b[reg - 40] = static_cast<uint8_t>(v & 0xFF);
    b[reg - 39] = static_cast<uint8_t>(v >> 8);
  };
  b[0] = r.torque;
  put16(42, sign15(r.goal));
  put16(46, 1024);  // Goal speed.
  put16(48, 1000);  // Torque limit.
  b[55 - 40] = 1;   // Lock.
  put16(56, sign15(r.position));
  put16(58, sign15(r.speed));
  put16(60, static_cast<uint16_t>(r.load >= 0 ? r.load : (0x0400 | -r.load)));
  b[62 - 40] = r.voltage;
  b[63 - 40] = r.temperature;
  put16(69, sign15(r.current));
  return b;
}

// A status packet: FF FF ID LEN STATUS DATA CHECKSUM.
Bytes status_packet(uint8_t id, const Bytes& data, uint8_t status = 0) {
  Bytes p = {0xFF, 0xFF, id, static_cast<uint8_t>(data.size() + 2), status};
  p.insert(p.end(), data.begin(), data.end());
  uint8_t sum = 0;
  for (size_t i = 2; i < p.size(); ++i) sum = static_cast<uint8_t>(sum + p[i]);
  p.push_back(static_cast<uint8_t>(~sum));
  return p;
}

// The serial port: what the firmware writes is recorded and, on a half-duplex line, comes back
// as an echo. The test puts servo bytes on the line at chosen times.
class Line : public Stream {
 public:
  uint32_t now_us = 1000;
  bool echo = true;
  Bytes written;

  size_t write(uint8_t byte) override {
    written.push_back(byte);
    const uint32_t start = tx_free_us_ > now_us ? tx_free_us_ : now_us;
    tx_free_us_ = start + kByteUs;
    if (echo) insert(tx_free_us_, byte);
    return 1;
  }
  using Print::write;
  int availableForWrite() override { return 191; }
  int available() override {
    int n = 0;
    for (const Rx& rx : rx_) {
      if (rx.at_us > now_us) break;
      ++n;
    }
    return n;
  }
  int read() override {
    if (rx_.empty() || rx_.front().at_us > now_us) return -1;
    const uint8_t byte = rx_.front().byte;
    rx_.pop_front();
    return byte;
  }
  // Puts `bytes` on the line, the first one complete at `at_us`. Returns when the last one is.
  uint32_t put(uint32_t at_us, const Bytes& bytes) {
    uint32_t t = at_us;
    for (uint8_t byte : bytes) {
      insert(t, byte);
      t += kByteUs;
    }
    return t - kByteUs;
  }
  uint32_t tx_end_us() const { return tx_free_us_; }

 private:
  struct Rx {
    uint32_t at_us;
    uint8_t byte;
  };
  void insert(uint32_t at_us, uint8_t byte) {
    auto it = rx_.end();
    while (it != rx_.begin() && (it - 1)->at_us > at_us) --it;
    rx_.insert(it, Rx{at_us, byte});
  }
  std::deque<Rx> rx_;
  uint32_t tx_free_us_ = 0;
};

// Polls the bus until its transaction ends; returns the outcome and leaves the time there.
ServoBus::Result finish(ServoBus* bus, Line* line) {
  for (int i = 0; i < 100000; ++i) {
    line->now_us += 5;
    const ServoBus::Result result = bus->poll(line->now_us);
    if (result != ServoBus::Result::kBusy) return result;
  }
  return ServoBus::Result::kBusy;
}

constexpr uint32_t kReturnDelayUs = 500;  // The servo's own delay before it answers.

// ---------------------------------------------------------------------------------------------
// Part 1: reply path
// ---------------------------------------------------------------------------------------------

struct BusFixture {
  Line line;
  ServoBus bus;
  BusFixture() {
    bus.begin(line, 1000000);
    bus.set_writes_enabled(true);
  }
  bool read(uint8_t id) {
    return bus.start_read(id, hg::sts::kPollStart, hg::sts::kPollLength, line.now_us);
  }
  // When a servo that got the request just sent would start to answer.
  uint32_t reply_at() const { return line.tx_end_us() + kReturnDelayUs; }
};

void check_decoded(const ServoBus& bus, const Registers& expect) {
  CHECK(bus.reply_length() == hg::sts::kPollLength);
  const hg::sts::PollData data = hg::sts::decode_poll(bus.reply_data());
  CHECK(data.feedback.temperature == expect.temperature);
  CHECK(data.feedback.voltage == expect.voltage);
  CHECK(data.feedback.current == expect.current);
  CHECK(data.feedback.position == expect.position);
  CHECK(data.feedback.speed == expect.speed);
  CHECK(data.feedback.load == expect.load);
  CHECK(data.goal == expect.goal);
  CHECK(data.torque_enable == expect.torque);
}

Registers moving_hip() {
  Registers r;
  r.torque = 1;
  r.goal = 2300;
  r.position = 2291;
  r.speed = -1810;
  r.load = -412;
  r.voltage = 118;
  r.temperature = 31;
  r.current = -287;
  return r;
}

void test_echo_then_reply() {
  g_context = "echo then reply";
  for (bool echo : {true, false}) {
    BusFixture f;
    f.line.echo = echo;
    const Registers hip = moving_hip();
    CHECK(f.read(1));
    f.line.put(f.reply_at(), status_packet(1, poll_block(hip)));
    CHECK(finish(&f.bus, &f.line) == ServoBus::Result::kOk);
    check_decoded(f.bus, hip);
    CHECK(f.bus.rejected_packets() == 0);
    // Reply time: return delay plus the 37 bytes of the reply.
    CHECK(f.bus.reply_time_us() >= 860 && f.bus.reply_time_us() <= 900);
  }
}

void test_slow_servo_is_still_in_time() {
  g_context = "slow servo";
  // 1.3 ms from request to complete reply: the 1.0 ms window used before cut this off.
  BusFixture f;
  const Registers hip = moving_hip();
  CHECK(f.read(1));
  f.line.put(f.reply_at() + 430, status_packet(1, poll_block(hip)));
  CHECK(finish(&f.bus, &f.line) == ServoBus::Result::kOk);
  check_decoded(f.bus, hip);
}

void test_late_reply_to_previous_request() {
  g_context = "late reply to the previous request";
  // The knee (ID 2) answers its earlier read late, while the hip (ID 1) is being read.
  Registers knee;
  knee.temperature = 68;  // Would be a fault if it were taken for the hip.
  knee.voltage = 68;
  knee.position = 1500;
  const Registers hip = moving_hip();
  {
    BusFixture f;
    CHECK(f.read(1));
    const uint32_t end = f.line.put(f.line.tx_end_us() + 30, status_packet(2, poll_block(knee)));
    f.line.put(end + 200, status_packet(1, poll_block(hip)));
    CHECK(finish(&f.bus, &f.line) == ServoBus::Result::kOk);
    check_decoded(f.bus, hip);  // The hip's own data, not the knee's.
    CHECK(f.bus.rejected_packets() == 1);
  }
  {
    // Only the wrong servo answers: nothing is accepted, and the outcome says why.
    BusFixture f;
    CHECK(f.read(1));
    f.line.put(f.reply_at(), status_packet(2, poll_block(knee)));
    CHECK(finish(&f.bus, &f.line) == ServoBus::Result::kBadReply);
    CHECK(f.bus.rejected_packets() == 1);
  }
}

void test_wrong_length_and_bad_checksum() {
  g_context = "wrong length, bad checksum";
  const Registers hip = moving_hip();
  {
    // A reply of the right servo but to another request (1 byte instead of 31).
    BusFixture f;
    CHECK(f.read(1));
    f.line.put(f.reply_at(), status_packet(1, Bytes{0}));
    CHECK(finish(&f.bus, &f.line) == ServoBus::Result::kBadReply);
  }
  {
    BusFixture f;
    CHECK(f.read(1));
    Bytes damaged = status_packet(1, poll_block(hip));
    damaged[5 + 23] = 120;  // The temperature byte changed on the wire.
    f.line.put(f.reply_at(), damaged);
    CHECK(finish(&f.bus, &f.line) == ServoBus::Result::kNoReply);
  }
}

void test_truncated_reply() {
  g_context = "truncated reply";
  const Registers hip = moving_hip();
  Registers knee;
  knee.position = 1777;
  knee.temperature = 29;
  const Bytes reply = status_packet(1, poll_block(hip));
  const Bytes head(reply.begin(), reply.begin() + 20);
  const Bytes tail(reply.begin() + 20, reply.end());
  {
    // The reply stops half way: not accepted. Its rest arrives after the reply window: the bus
    // stays busy while it comes in, and it is not mixed into the next read.
    BusFixture f;
    CHECK(f.read(1));
    f.line.put(f.reply_at(), head);
    const uint32_t window_end = f.line.tx_end_us() + 2000;
    const uint32_t tail_end = f.line.put(window_end + 40, tail);
    CHECK(finish(&f.bus, &f.line) == ServoBus::Result::kNoReply);
    CHECK(f.line.now_us >= tail_end + 150);  // Not free before the line had been silent.
    CHECK(f.read(2));
    CHECK(f.bus.stale_bytes() == 0);  // The late bytes were already discarded.
    f.line.put(f.reply_at(), status_packet(2, poll_block(knee)));
    CHECK(finish(&f.bus, &f.line) == ServoBus::Result::kOk);
    check_decoded(f.bus, knee);
  }
  {
    // Worst case: the rest arrives only after the next request has gone out.
    BusFixture f;
    CHECK(f.read(1));
    f.line.put(f.reply_at(), head);
    CHECK(finish(&f.bus, &f.line) == ServoBus::Result::kNoReply);
    CHECK(f.read(2));
    const uint32_t tail_end = f.line.put(f.line.tx_end_us() + 20, tail);
    f.line.put(tail_end + 300, status_packet(2, poll_block(knee)));
    CHECK(finish(&f.bus, &f.line) == ServoBus::Result::kOk);
    check_decoded(f.bus, knee);
  }
}

void test_no_new_request_while_previous_can_answer() {
  g_context = "no new request while the previous one can answer";
  BusFixture f;
  CHECK(f.read(1));
  const uint32_t window_end = f.line.tx_end_us() + 2000;
  // Inside the reply window the bus is busy and refuses a new request.
  for (int i = 0; i < 200; ++i) {
    f.line.now_us += 10;
    if (f.line.now_us >= window_end) break;
    CHECK(f.bus.poll(f.line.now_us) == ServoBus::Result::kBusy);
    CHECK(!f.read(2));
  }
  CHECK(finish(&f.bus, &f.line) == ServoBus::Result::kNoReply);
  CHECK(f.line.now_us >= window_end);
}

void test_sync_write_echo_then_read_reply() {
  g_context = "sync write echo, then read reply";
  const Registers hip = moving_hip();
  const uint8_t ids[2] = {1, 2};
  uint8_t goals[2 * hg::sts::kGoalBlockLength];
  hg::sts::encode_goal_block(2300, 5120, goals);
  hg::sts::encode_goal_block(1500, 5120, goals + hg::sts::kGoalBlockLength);
  {
    // Normal order: the echo of the sync write is discarded with the write.
    BusFixture f;
    CHECK(f.bus.start_sync_write(hg::sts::kGoalBlockStart, hg::sts::kGoalBlockLength, ids, goals, 2,
                                 f.line.now_us));
    CHECK(finish(&f.bus, &f.line) == ServoBus::Result::kOk);
    CHECK(f.read(1));
    CHECK(f.bus.stale_bytes() == 0);
    f.line.put(f.reply_at(), status_packet(1, poll_block(hip)));
    CHECK(finish(&f.bus, &f.line) == ServoBus::Result::kOk);
    check_decoded(f.bus, hip);
    CHECK(f.bus.rejected_packets() == 0);
  }
  {
    // The whole sync-write packet shows up inside the read's reply window (as if its echo were
    // late): it is a valid packet, but not the reply, and the real reply is still accepted.
    BusFixture f;
    f.line.echo = false;
    CHECK(f.read(1));
    Bytes sync = {0xFF, 0xFF, 0xFE, 0x14, 0x83, 0x29, 0x07};
    sync.push_back(1);
    sync.insert(sync.end(), goals, goals + 7);
    sync.push_back(2);
    sync.insert(sync.end(), goals + 7, goals + 14);
    uint8_t sum = 0;
    for (size_t i = 2; i < sync.size(); ++i) sum = static_cast<uint8_t>(sum + sync[i]);
    sync.push_back(static_cast<uint8_t>(~sum));
    const uint32_t end = f.line.put(f.line.tx_end_us() + 20, sync);
    f.line.put(end + 300, status_packet(1, poll_block(hip)));
    CHECK(finish(&f.bus, &f.line) == ServoBus::Result::kOk);
    check_decoded(f.bus, hip);
    CHECK(f.bus.rejected_packets() == 1);
  }
}

// ---------------------------------------------------------------------------------------------
// Part 2: filter and safety monitor, through ServoManager and JointController
// ---------------------------------------------------------------------------------------------

// A scripted hip servo (ID 1) on the line, the real servo I/O and the real safety monitor.
// Every read of registers 40..70 is answered with the next temperature of the script.
struct Rig {
  Line line;
  hg::ServoManager servos;
  hg::JointController joints;
  hg::PostureStateMachine posture;
  hg::RobotPose pose;
  Registers hip;
  std::vector<int> temperatures;  // Per reading; the last one repeats.
  size_t readings = 0;
  size_t handled = 0;  // Bytes of line.written already answered.
  uint32_t next_tick_us = 0;
  std::vector<int> seen;  // Temperature of every sample the safety monitor was given.
  uint32_t seen_sequence = 0;

  Rig() {
    servos.begin(line, 1000000);
    servos.set_writes_enabled(true);
    hg::JointCalibration calibration[hg::kNumJoints];
    joints.begin(servos.samples(), calibration);
    hg::reference_pose(hg::Mode::kLie, &pose);
    next_tick_us = line.now_us;
  }

  // Answers the requests the firmware has written since the last call.
  void serve() {
    const Bytes& w = line.written;
    while (w.size() - handled >= 6) {
      const size_t size = w[handled + 3] + 4u;
      if (w.size() - handled < size) return;
      const uint8_t id = w[handled + 2];
      const uint8_t instruction = w[handled + 4];
      if (id == 1 && instruction == hg::sts::kInstPing) {
        line.put(line.tx_end_us() + kReturnDelayUs, status_packet(1, Bytes{}));
      } else if (id == 1 && instruction == hg::sts::kInstRead) {
        if (w[handled + 5] == hg::sts::kRegOperatingMode) {
          line.put(line.tx_end_us() + kReturnDelayUs, status_packet(1, Bytes{0}));
        } else {
          const size_t n = readings < temperatures.size() ? readings : temperatures.size() - 1;
          hip.temperature = static_cast<uint8_t>(temperatures[n]);
          ++readings;
          line.put(line.tx_end_us() + kReturnDelayUs, status_packet(1, poll_block(hip)));
        }
      }
      handled += size;
    }
  }

  // Runs the firmware's loop until `fault` is latched. Returns false if it never is.
  bool run_until_fault(uint16_t fault) {
    for (int guard = 0; guard < 4000000; ++guard) {
      if ((joints.fault_bits() & fault) != 0) return true;
      step();
    }
    return false;
  }

  // True if the last sample the monitor saw was exactly the third in a row at or above
  // `threshold`: the fault may latch on that one and on no earlier one.
  bool third_in_a_row(int threshold) const {
    const size_t n = seen.size();
    return n >= 4 && seen[n - 1] >= threshold && seen[n - 2] >= threshold &&
           seen[n - 3] >= threshold && seen[n - 4] < threshold;
  }

  // Runs the firmware's loop until the hip has been read `count` more times.
  void run_readings(size_t count) {
    const size_t until = readings + count;
    for (int guard = 0; guard < 4000000 && readings < until; ++guard) step();
    for (int i = 0; i < 400; ++i) step();  // Let the last reply come in and be checked.
  }

  void step() {
    line.now_us += 10;
    const uint32_t now_ms = line.now_us / 1000;
    servos.poll(now_ms, line.now_us);
    serve();
    if (line.now_us >= next_tick_us) {
      next_tick_us += 5000;
      posture.on_heartbeat(now_ms);
      posture.tick(now_ms);
      const hg::ServoSample& sample = servos.samples()[0];
      if (sample.present && sample.sequence != seen_sequence) {
        seen_sequence = sample.sequence;
        seen.push_back(sample.temperature);
      }
      joints.update(now_ms, posture, pose);
      posture.set_external_faults(joints.fault_bits(), now_ms);
      servos.on_control_tick(joints.plan(), now_ms, line.now_us);
      serve();
    }
  }
};

void test_single_spike_does_not_latch() {
  g_context = "single spike";
  for (int spike : {120, 68, 255, 0}) {
    Rig rig;
    rig.temperatures = {27, 27, 27, 27, 27, spike, 27, 27, 27, 27};
    rig.run_readings(40);
    CHECK(rig.joints.fault_bits() == 0);  // 27, spike, 27: no fault.
    CHECK(rig.servos.samples()[0].present);
    CHECK(rig.servos.samples()[0].temperature == 27);
    CHECK(rig.servos.stats(0).rejected == 1);  // Counted, with the value that was refused.
    CHECK(rig.servos.stats(0).last_rejected_temperature == spike);
    CHECK(rig.servos.stats(0).read_errors == 0);
  }
}

void test_sustained_rise_latches_at_the_thresholds() {
  g_context = "sustained rise";
  {
    // A real rise, +2 deg C per reading: 27, 29, ..., 63, 65, 67, 69, 71, 73, 75, 75, ...
    Rig rig;
    for (int t = 27; t <= 75; t += 2) rig.temperatures.push_back(t);
    CHECK(rig.run_until_fault(hg::kFaultServoHot));
    CHECK(rig.third_in_a_row(hg::kHotTemperatureC));  // 65, 67, 69: latched at 69, not before.
    CHECK(rig.seen.back() == 69);
    CHECK(rig.joints.fault_bits() == hg::kFaultServoHot);
    hg::FaultPayload cause;
    CHECK(rig.joints.fault_cause(hg::kFaultServoHot, &cause) && cause.joint == 0 &&
          cause.value == 69);
    CHECK(rig.run_until_fault(hg::kFaultServoOverheat));
    CHECK(rig.third_in_a_row(hg::kOverheatTemperatureC));  // 71, 73, 75: latched at 75.
    CHECK(rig.seen.back() == 75);
    CHECK(rig.servos.stats(0).rejected == 0);  // A real rise is never taken for a bad reading.
  }
  {
    // Exactly at the thresholds: 64 deg C for a long time is no fault; 65 is SERVO_HOT; 69 is
    // still only SERVO_HOT; 70 is SERVO_OVERHEAT.
    Rig rig;
    for (int t = 27; t <= 62; t += 5) rig.temperatures.push_back(t);
    rig.temperatures.insert(rig.temperatures.end(), 40, 64);
    rig.run_readings(rig.temperatures.size());
    CHECK(rig.joints.fault_bits() == 0);
    CHECK(rig.seen.back() == 64);
    rig.temperatures.insert(rig.temperatures.end(), 3, 65);
    rig.temperatures.insert(rig.temperatures.end(), 40, 69);
    CHECK(rig.run_until_fault(hg::kFaultServoHot));
    CHECK(rig.third_in_a_row(hg::kHotTemperatureC));
    CHECK(rig.seen.back() == 65);
    rig.run_readings(30);
    CHECK(rig.seen.back() == 69);
    CHECK(rig.joints.fault_bits() == hg::kFaultServoHot);
    const size_t now = rig.readings;
    rig.temperatures.resize(now);
    rig.temperatures.insert(rig.temperatures.end(), 10, 70);
    CHECK(rig.run_until_fault(hg::kFaultServoOverheat));
    CHECK(rig.third_in_a_row(hg::kOverheatTemperatureC));
    CHECK(rig.seen.back() == 70);
  }
}

void test_repeated_bad_readings_drop_the_servo() {
  g_context = "repeated bad readings";
  // The reading jumps and stays wrong: more than 3 refused in a row, and the servo counts as
  // missing (for a driven joint that is the SERVO_MISSING fault). No temperature fault.
  Rig rig;
  rig.temperatures = {27, 27, 27, 27, 120};
  rig.run_readings(4);
  CHECK(rig.servos.samples()[0].present);
  rig.run_readings(3);
  CHECK(rig.servos.samples()[0].present);  // 3 in a row: still tracked.
  rig.run_readings(1);
  CHECK(!rig.servos.samples()[0].present);  // The 4th: dropped.
  rig.run_readings(20);
  CHECK(!rig.servos.samples()[0].present);  // 120 deg C is never accepted as a reading.
  CHECK((rig.joints.fault_bits() & (hg::kFaultServoHot | hg::kFaultServoOverheat)) == 0);
  CHECK(rig.servos.stats(0).rejected >= 4);
  CHECK(rig.servos.stats(0).last_rejected_temperature == 120);
}

}  // namespace

int main() {
  test_echo_then_reply();
  test_slow_servo_is_still_in_time();
  test_late_reply_to_previous_request();
  test_wrong_length_and_bad_checksum();
  test_truncated_reply();
  test_no_new_request_while_previous_can_answer();
  test_sync_write_echo_then_read_reply();
  test_single_spike_does_not_latch();
  test_sustained_rise_latches_at_the_thresholds();
  test_repeated_bad_readings_drop_the_servo();
  std::printf("servo bus check: %d checks, %d failures\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 1;
}
