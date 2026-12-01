// SPDX-License-Identifier: Apache-2.0
//
// Host-side command-line wrapper around common/include/protocol.h, driven by test_protocol.py.
// Bytes are passed and printed as lowercase hex strings ("" for no bytes).
//
//   protocol_tool crc <hex>                      -> crc as 4 hex digits
//   protocol_tool encode <type> <payload-hex>    -> frame hex (exit 1 if rejected)
//   protocol_tool parse                          -> reads stream hex from stdin, prints
//                                                   "frame <type> <payload-hex>" per frame, then
//                                                   "counters <ok> <crc> <length> <dropped>"
//   protocol_tool pack-heartbeat <sequence>      -> payload hex
//   protocol_tool unpack-heartbeat <payload-hex> -> sequence, or "invalid"
//   protocol_tool pack-status <mode> <gait> <faults>  -> payload hex
//   protocol_tool unpack-status <payload-hex>    -> "<mode> <gait> <faults>", or "invalid"
//   protocol_tool pack-mode <mode>               -> payload hex
//   protocol_tool unpack-mode <payload-hex>      -> mode, or "invalid"
//   protocol_tool valid-modes                    -> every value 0..255 accepted by is_valid_mode
//   protocol_tool pack-joint-state <24 numbers>  -> payload hex (position, current, temp) x 8
//   protocol_tool unpack-joint-state <hex>       -> 24 numbers, or "invalid"
//   protocol_tool pack-servo-state <first-id> <32 numbers>  -> payload hex; per servo: present,
//                                                   position, speed, load, current, voltage,
//                                                   temperature, status
//   protocol_tool unpack-servo-state <hex>       -> first-id and 32 numbers, or "invalid"
//   protocol_tool pack-calibration <op> <joint> <direction> <reference>  -> payload hex
//   protocol_tool unpack-calibration <hex>       -> the 4 numbers, or "invalid"
//   protocol_tool pack-joint-target <joint> <cdeg>  -> payload hex
//   protocol_tool unpack-joint-target <hex>      -> "<joint> <cdeg>", or "invalid"
//   protocol_tool pack-speed-limit <ddeg/s>      -> payload hex
//   protocol_tool unpack-speed-limit <hex>       -> speed limit, or "invalid"
//   protocol_tool pack-fault <fault> <joint> <value>  -> payload hex
//   protocol_tool unpack-fault <hex>             -> the 3 numbers, or "invalid"
//   protocol_tool pack-joint-status <speed> <32 numbers>  -> payload hex; per joint: flags,
//                                                   block, reference, target
//   protocol_tool unpack-joint-status <hex>      -> speed and 32 numbers, or "invalid"
//   protocol_tool pack-cmd-vel <vx> <wz>         -> payload hex
//   protocol_tool unpack-cmd-vel <hex>           -> "<vx> <wz>", or "invalid"
//   protocol_tool pack-body-state <x> <y> <z> <roll> <pitch> <yaw>  -> payload hex
//   protocol_tool unpack-body-state <hex>        -> the 6 numbers, or "invalid"
//   protocol_tool pack-servo-stats <32 numbers>  -> payload hex; per servo: read errors,
//                                                   rejected, last rejected temperature,
//                                                   longest reply time
//   protocol_tool unpack-servo-stats <hex>       -> 32 numbers, or "invalid"
//   protocol_tool pack-ack <command> <result> <joint> <value>  -> payload hex
//   protocol_tool unpack-ack <hex>               -> the 4 numbers, or "invalid"
//
// Numeric arguments accept decimal or 0x-prefixed hex.

#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <iterator>
#include <string>
#include <vector>

#include "protocol.h"

namespace {

bool parse_hex(const std::string& text, std::vector<uint8_t>* out) {
  out->clear();
  std::string digits;
  for (char c : text) {
    if (c != ' ' && c != '\n' && c != '\r' && c != '\t') digits.push_back(c);
  }
  if (digits.size() % 2 != 0) return false;
  for (size_t i = 0; i < digits.size(); i += 2) {
    char* end = nullptr;
    const std::string byte = digits.substr(i, 2);
    const long value = std::strtol(byte.c_str(), &end, 16);
    if (end != byte.c_str() + 2) return false;
    out->push_back(static_cast<uint8_t>(value));
  }
  return true;
}

std::string to_hex(const uint8_t* data, size_t len) {
  static const char kDigits[] = "0123456789abcdef";
  std::string s;
  for (size_t i = 0; i < len; ++i) {
    s.push_back(kDigits[data[i] >> 4]);
    s.push_back(kDigits[data[i] & 0x0F]);
  }
  return s;
}

unsigned long parse_number(const char* text) { return std::strtoul(text, nullptr, 0); }

long parse_signed(const char* text) { return std::strtol(text, nullptr, 0); }

void print_hex(const uint8_t* data, size_t len) { std::printf("%s\n", to_hex(data, len).c_str()); }

int usage() {
  std::fprintf(stderr, "usage: protocol_tool <command> [args...] (see source)\n");
  return 2;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) return usage();
  const std::string cmd = argv[1];
  std::vector<uint8_t> bytes;

  if (cmd == "crc" && argc == 3) {
    if (!parse_hex(argv[2], &bytes)) return usage();
    std::printf("%04x\n", hg::crc16_ccitt_false(bytes.data(), bytes.size()));
    return 0;
  }

  if (cmd == "encode" && argc == 4) {
    if (!parse_hex(argv[3], &bytes)) return usage();
    uint8_t frame[hg::kMaxFrameSize + 16];
    const size_t n = hg::encode_frame(static_cast<uint8_t>(parse_number(argv[2])),
                                      bytes.empty() ? nullptr : bytes.data(), bytes.size(), frame,
                                      sizeof(frame));
    if (n == 0) {
      std::printf("rejected\n");
      return 1;
    }
    std::printf("%s\n", to_hex(frame, n).c_str());
    return 0;
  }

  if (cmd == "parse" && argc == 2) {
    const std::string input((std::istreambuf_iterator<char>(std::cin)),
                            std::istreambuf_iterator<char>());
    if (!parse_hex(input, &bytes)) return usage();
    hg::FrameParser parser;
    for (uint8_t b : bytes) {
      if (parser.feed(b)) {
        do {
          std::printf("frame %02x %s\n", parser.type(),
                      to_hex(parser.payload(), parser.length()).c_str());
        } while (parser.poll());
      }
    }
    std::printf("counters %lu %lu %lu %lu\n", static_cast<unsigned long>(parser.frames_ok()),
                static_cast<unsigned long>(parser.crc_errors()),
                static_cast<unsigned long>(parser.length_errors()),
                static_cast<unsigned long>(parser.dropped_bytes()));
    return 0;
  }

  if (cmd == "pack-heartbeat" && argc == 3) {
    uint8_t payload[hg::kHeartbeatPayloadSize];
    hg::pack_heartbeat(static_cast<uint32_t>(parse_number(argv[2])), payload);
    std::printf("%s\n", to_hex(payload, sizeof(payload)).c_str());
    return 0;
  }

  if (cmd == "unpack-heartbeat" && argc == 3) {
    if (!parse_hex(argv[2], &bytes)) return usage();
    uint32_t sequence = 0;
    if (!hg::unpack_heartbeat(bytes.data(), bytes.size(), &sequence)) {
      std::printf("invalid\n");
      return 0;
    }
    std::printf("%lu\n", static_cast<unsigned long>(sequence));
    return 0;
  }

  if (cmd == "pack-status" && argc == 5) {
    hg::StatusPayload status;
    status.mode = static_cast<uint8_t>(parse_number(argv[2]));
    status.gait_phase = static_cast<uint8_t>(parse_number(argv[3]));
    status.fault_bits = static_cast<uint16_t>(parse_number(argv[4]));
    uint8_t payload[hg::kStatusPayloadSize];
    hg::pack_status(status, payload);
    std::printf("%s\n", to_hex(payload, sizeof(payload)).c_str());
    return 0;
  }

  if (cmd == "unpack-status" && argc == 3) {
    if (!parse_hex(argv[2], &bytes)) return usage();
    hg::StatusPayload status;
    if (!hg::unpack_status(bytes.data(), bytes.size(), &status)) {
      std::printf("invalid\n");
      return 0;
    }
    std::printf("%u %u %u\n", status.mode, status.gait_phase, status.fault_bits);
    return 0;
  }

  if (cmd == "pack-mode" && argc == 3) {
    uint8_t payload[hg::kModePayloadSize];
    hg::pack_mode(static_cast<uint8_t>(parse_number(argv[2])), payload);
    std::printf("%s\n", to_hex(payload, sizeof(payload)).c_str());
    return 0;
  }

  if (cmd == "unpack-mode" && argc == 3) {
    if (!parse_hex(argv[2], &bytes)) return usage();
    uint8_t mode = 0;
    if (!hg::unpack_mode(bytes.data(), bytes.size(), &mode)) {
      std::printf("invalid\n");
      return 0;
    }
    std::printf("%u\n", mode);
    return 0;
  }

  if (cmd == "pack-joint-state" && argc == 2 + 3 * static_cast<int>(hg::kNumJoints)) {
    hg::JointStateEntry joints[hg::kNumJoints];
    for (size_t i = 0; i < hg::kNumJoints; ++i) {
      joints[i].position_cdeg = static_cast<int16_t>(std::strtol(argv[2 + 3 * i], nullptr, 0));
      joints[i].current = static_cast<int16_t>(std::strtol(argv[3 + 3 * i], nullptr, 0));
      joints[i].temperature = static_cast<int8_t>(std::strtol(argv[4 + 3 * i], nullptr, 0));
    }
    uint8_t payload[hg::kJointStatePayloadSize];
    hg::pack_joint_state(joints, payload);
    std::printf("%s\n", to_hex(payload, sizeof(payload)).c_str());
    return 0;
  }

  if (cmd == "unpack-joint-state" && argc == 3) {
    if (!parse_hex(argv[2], &bytes)) return usage();
    hg::JointStateEntry joints[hg::kNumJoints];
    if (!hg::unpack_joint_state(bytes.data(), bytes.size(), joints)) {
      std::printf("invalid\n");
      return 0;
    }
    for (const hg::JointStateEntry& j : joints) {
      std::printf("%d %d %d ", j.position_cdeg, j.current, j.temperature);
    }
    std::printf("\n");
    return 0;
  }

  if (cmd == "pack-servo-state" && argc == 3 + 8 * static_cast<int>(hg::kServoStateGroupSize)) {
    hg::ServoStateEntry servos[hg::kServoStateGroupSize];
    for (size_t i = 0; i < hg::kServoStateGroupSize; ++i) {
      char** v = argv + 3 + 8 * i;
      servos[i].present = std::strtol(v[0], nullptr, 0) != 0;
      servos[i].position = static_cast<int16_t>(std::strtol(v[1], nullptr, 0));
      servos[i].speed = static_cast<int16_t>(std::strtol(v[2], nullptr, 0));
      servos[i].load = static_cast<int16_t>(std::strtol(v[3], nullptr, 0));
      servos[i].current = static_cast<int16_t>(std::strtol(v[4], nullptr, 0));
      servos[i].voltage = static_cast<uint8_t>(std::strtol(v[5], nullptr, 0));
      servos[i].temperature = static_cast<uint8_t>(std::strtol(v[6], nullptr, 0));
      servos[i].status = static_cast<uint8_t>(std::strtol(v[7], nullptr, 0));
    }
    uint8_t payload[hg::kServoStatePayloadSize];
    hg::pack_servo_state(static_cast<uint8_t>(parse_number(argv[2])), servos, payload);
    std::printf("%s\n", to_hex(payload, sizeof(payload)).c_str());
    return 0;
  }

  if (cmd == "unpack-servo-state" && argc == 3) {
    if (!parse_hex(argv[2], &bytes)) return usage();
    uint8_t first_id = 0;
    hg::ServoStateEntry servos[hg::kServoStateGroupSize];
    if (!hg::unpack_servo_state(bytes.data(), bytes.size(), &first_id, servos)) {
      std::printf("invalid\n");
      return 0;
    }
    std::printf("%u ", first_id);
    for (const hg::ServoStateEntry& s : servos) {
      std::printf("%d %d %d %d %d %u %u %u ", s.present ? 1 : 0, s.position, s.speed, s.load,
                  s.current, s.voltage, s.temperature, s.status);
    }
    std::printf("\n");
    return 0;
  }

  if (cmd == "pack-calibration" && argc == 6) {
    hg::CalibrationPayload c;
    c.operation = static_cast<uint8_t>(parse_number(argv[2]));
    c.joint = static_cast<uint8_t>(parse_number(argv[3]));
    c.direction = static_cast<int8_t>(parse_signed(argv[4]));
    c.reference = static_cast<int16_t>(parse_signed(argv[5]));
    uint8_t payload[hg::kCalibrationPayloadSize];
    hg::pack_calibration(c, payload);
    print_hex(payload, sizeof(payload));
    return 0;
  }

  if (cmd == "unpack-calibration" && argc == 3) {
    if (!parse_hex(argv[2], &bytes)) return usage();
    hg::CalibrationPayload c;
    if (!hg::unpack_calibration(bytes.data(), bytes.size(), &c)) {
      std::printf("invalid\n");
      return 0;
    }
    std::printf("%u %u %d %d\n", c.operation, c.joint, c.direction, c.reference);
    return 0;
  }

  if (cmd == "pack-joint-target" && argc == 4) {
    uint8_t payload[hg::kJointTargetPayloadSize];
    hg::pack_joint_target(static_cast<uint8_t>(parse_number(argv[2])),
                          static_cast<int16_t>(parse_signed(argv[3])), payload);
    print_hex(payload, sizeof(payload));
    return 0;
  }

  if (cmd == "unpack-joint-target" && argc == 3) {
    if (!parse_hex(argv[2], &bytes)) return usage();
    uint8_t joint = 0;
    int16_t angle_cdeg = 0;
    if (!hg::unpack_joint_target(bytes.data(), bytes.size(), &joint, &angle_cdeg)) {
      std::printf("invalid\n");
      return 0;
    }
    std::printf("%u %d\n", joint, angle_cdeg);
    return 0;
  }

  if (cmd == "pack-speed-limit" && argc == 3) {
    uint8_t payload[hg::kSpeedLimitPayloadSize];
    hg::pack_speed_limit(static_cast<uint16_t>(parse_number(argv[2])), payload);
    print_hex(payload, sizeof(payload));
    return 0;
  }

  if (cmd == "unpack-speed-limit" && argc == 3) {
    if (!parse_hex(argv[2], &bytes)) return usage();
    uint16_t speed = 0;
    if (!hg::unpack_speed_limit(bytes.data(), bytes.size(), &speed)) {
      std::printf("invalid\n");
      return 0;
    }
    std::printf("%u\n", speed);
    return 0;
  }

  if (cmd == "pack-fault" && argc == 5) {
    hg::FaultPayload f;
    f.fault = static_cast<uint16_t>(parse_number(argv[2]));
    f.joint = static_cast<uint8_t>(parse_number(argv[3]));
    f.value = static_cast<int16_t>(parse_signed(argv[4]));
    uint8_t payload[hg::kFaultPayloadSize];
    hg::pack_fault(f, payload);
    print_hex(payload, sizeof(payload));
    return 0;
  }

  if (cmd == "unpack-fault" && argc == 3) {
    if (!parse_hex(argv[2], &bytes)) return usage();
    hg::FaultPayload f;
    if (!hg::unpack_fault(bytes.data(), bytes.size(), &f)) {
      std::printf("invalid\n");
      return 0;
    }
    std::printf("%u %u %d\n", f.fault, f.joint, f.value);
    return 0;
  }

  if (cmd == "pack-joint-status" && argc == 3 + 4 * static_cast<int>(hg::kNumJoints)) {
    hg::JointStatusEntry joints[hg::kNumJoints];
    for (size_t i = 0; i < hg::kNumJoints; ++i) {
      char** v = argv + 3 + 4 * i;
      joints[i].flags = static_cast<uint8_t>(parse_number(v[0]));
      joints[i].block = static_cast<uint8_t>(parse_number(v[1]));
      joints[i].reference = static_cast<int16_t>(parse_signed(v[2]));
      joints[i].target_cdeg = static_cast<int16_t>(parse_signed(v[3]));
    }
    uint8_t payload[hg::kJointStatusPayloadSize];
    hg::pack_joint_status(static_cast<uint16_t>(parse_number(argv[2])), joints, payload);
    print_hex(payload, sizeof(payload));
    return 0;
  }

  if (cmd == "unpack-joint-status" && argc == 3) {
    if (!parse_hex(argv[2], &bytes)) return usage();
    uint16_t speed = 0;
    hg::JointStatusEntry joints[hg::kNumJoints];
    if (!hg::unpack_joint_status(bytes.data(), bytes.size(), &speed, joints)) {
      std::printf("invalid\n");
      return 0;
    }
    std::printf("%u ", speed);
    for (const hg::JointStatusEntry& j : joints) {
      std::printf("%u %u %d %d ", j.flags, j.block, j.reference, j.target_cdeg);
    }
    std::printf("\n");
    return 0;
  }

  if (cmd == "pack-cmd-vel" && argc == 4) {
    uint8_t payload[hg::kCmdVelPayloadSize];
    hg::pack_cmd_vel(static_cast<int16_t>(parse_signed(argv[2])),
                     static_cast<int16_t>(parse_signed(argv[3])), payload);
    print_hex(payload, sizeof(payload));
    return 0;
  }

  if (cmd == "unpack-cmd-vel" && argc == 3) {
    if (!parse_hex(argv[2], &bytes)) return usage();
    int16_t vx = 0;
    int16_t wz = 0;
    if (!hg::unpack_cmd_vel(bytes.data(), bytes.size(), &vx, &wz)) {
      std::printf("invalid\n");
      return 0;
    }
    std::printf("%d %d\n", vx, wz);
    return 0;
  }

  if (cmd == "pack-body-state" && argc == 8) {
    hg::BodyStatePayload b;
    b.x = static_cast<int32_t>(parse_signed(argv[2]));
    b.y = static_cast<int32_t>(parse_signed(argv[3]));
    b.z = static_cast<int16_t>(parse_signed(argv[4]));
    b.roll = static_cast<int16_t>(parse_signed(argv[5]));
    b.pitch = static_cast<int16_t>(parse_signed(argv[6]));
    b.yaw = static_cast<int16_t>(parse_signed(argv[7]));
    uint8_t payload[hg::kBodyStatePayloadSize];
    hg::pack_body_state(b, payload);
    print_hex(payload, sizeof(payload));
    return 0;
  }

  if (cmd == "unpack-body-state" && argc == 3) {
    if (!parse_hex(argv[2], &bytes)) return usage();
    hg::BodyStatePayload b;
    if (!hg::unpack_body_state(bytes.data(), bytes.size(), &b)) {
      std::printf("invalid\n");
      return 0;
    }
    std::printf("%d %d %d %d %d %d\n", static_cast<int>(b.x), static_cast<int>(b.y), b.z, b.roll,
                b.pitch, b.yaw);
    return 0;
  }

  if (cmd == "pack-servo-stats" && argc == 2 + 4 * static_cast<int>(hg::kNumServos)) {
    hg::ServoStatsEntry servos[hg::kNumServos];
    for (size_t i = 0; i < hg::kNumServos; ++i) {
      char** v = argv + 2 + 4 * i;
      servos[i].read_errors = static_cast<uint16_t>(parse_number(v[0]));
      servos[i].rejected = static_cast<uint16_t>(parse_number(v[1]));
      servos[i].last_rejected_temperature = static_cast<uint8_t>(parse_number(v[2]));
      servos[i].reply_time_max_us = static_cast<uint16_t>(parse_number(v[3]));
    }
    uint8_t payload[hg::kServoStatsPayloadSize];
    hg::pack_servo_stats(servos, payload);
    print_hex(payload, sizeof(payload));
    return 0;
  }

  if (cmd == "unpack-servo-stats" && argc == 3) {
    if (!parse_hex(argv[2], &bytes)) return usage();
    hg::ServoStatsEntry servos[hg::kNumServos];
    if (!hg::unpack_servo_stats(bytes.data(), bytes.size(), servos)) {
      std::printf("invalid\n");
      return 0;
    }
    for (const hg::ServoStatsEntry& s : servos) {
      std::printf("%u %u %u %u ", s.read_errors, s.rejected, s.last_rejected_temperature,
                  s.reply_time_max_us);
    }
    std::printf("\n");
    return 0;
  }

  if (cmd == "pack-ack" && argc == 6) {
    hg::AckPayload a;
    a.command = static_cast<uint8_t>(parse_number(argv[2]));
    a.result = static_cast<uint8_t>(parse_number(argv[3]));
    a.joint = static_cast<uint8_t>(parse_number(argv[4]));
    a.value = static_cast<int16_t>(parse_signed(argv[5]));
    uint8_t payload[hg::kAckPayloadSize];
    hg::pack_ack(a, payload);
    print_hex(payload, sizeof(payload));
    return 0;
  }

  if (cmd == "unpack-ack" && argc == 3) {
    if (!parse_hex(argv[2], &bytes)) return usage();
    hg::AckPayload a;
    if (!hg::unpack_ack(bytes.data(), bytes.size(), &a)) {
      std::printf("invalid\n");
      return 0;
    }
    std::printf("%u %u %u %d\n", a.command, a.result, a.joint, a.value);
    return 0;
  }

  if (cmd == "valid-modes" && argc == 2) {
    for (unsigned v = 0; v <= 0xFF; ++v) {
      if (hg::is_valid_mode(static_cast<uint8_t>(v))) std::printf("%u\n", v);
    }
    return 0;
  }

  return usage();
}
