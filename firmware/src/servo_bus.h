// SPDX-License-Identifier: Apache-2.0
//
// Feetech servo bus: one request/reply transaction at a time on a half-duplex serial port, as a
// non-blocking state machine. Not for use from an interrupt: call everything from loop().
//
// Never blocks:
//   - start_*() refuses (returns false) unless the port can take the whole request at once, so
//     the port's write() never waits for buffer space;
//   - poll() reads only bytes that have already arrived, a bounded number per call;
//   - nothing waits for the servo: a transaction ends on its reply or when its time is up.
//
// A reply is only ever taken from the servo it was asked of:
//   - Before a request is sent, everything already received is thrown away.
//   - A reply counts only if it has the ID that was asked and the length that was asked for.
//     Any other packet in the reply window (another servo, another length, a failed checksum)
//     is counted as rejected and the bus keeps listening for the right one.
//   - The reply window is long enough for the slowest servo: up to 2 ms after the request (the
//     servo's own return delay can be 0.5 ms, and a 37-byte reply takes 0.37 ms).
//   - When the window closes without the right reply, the bus stays busy until the line has
//     been silent for a while, and discards what arrives. So a new request never starts while
//     the previous one may still be answered, and a late answer cannot be taken for the next.
//   - The echo of a sync write is read and discarded as part of that write.
//
// Writes are guarded twice:
//   - WRITE and SYNC WRITE are refused until set_writes_enabled(true);
//   - even then, only torque enable (0 or 1) and the goal registers can be written
//     (sts::is_allowed_write): never a servo's EEPROM, its EEPROM lock, or the value 128 to
//     torque enable, which would store a new zero offset in the servo.

#ifndef HG_FIRMWARE_SERVO_BUS_H_
#define HG_FIRMWARE_SERVO_BUS_H_

#include <Arduino.h>

#include "servo_packet.h"
#include "servo_registers.h"

namespace hg {

class ServoBus {
 public:
  enum class Result : uint8_t {
    kIdle,      // No transaction in progress.
    kBusy,      // Waiting for the reply, for the request to be sent, or for a silent line.
    kOk,        // The reply to this request was received (or a sync write was sent).
    kNoReply,   // Nothing arrived in the reply window that could be a reply.
    kBadReply,  // Only other packets arrived in the reply window (see rejected_packets()).
  };

  // `port` must already be open in half-duplex mode at `baud`.
  void begin(Stream& port, uint32_t baud);

  bool busy() const { return state_ != State::kIdle; }

  // Each start_*() sends one request and returns true, or returns false without sending when a
  // transaction is in progress, the arguments are invalid, or the port cannot take the request
  // without blocking. `now_us` is micros().
  bool start_ping(uint8_t id, uint32_t now_us);
  bool start_read(uint8_t id, uint8_t address, uint8_t count, uint32_t now_us);
  // Refused unless writes are enabled and the write is allowed (see above).
  bool start_write(uint8_t id, uint8_t address, const uint8_t* data, uint8_t count,
                   uint32_t now_us);
  // Broadcast, no reply. Refused unless writes are enabled and the write is allowed for every
  // servo. A sync write of a goal to 8 servos is 72 bytes, more than the Teensy's default
  // 64-byte transmit buffer: the port needs extra transmit memory (addMemoryForWrite).
  bool start_sync_write(uint8_t address, uint8_t bytes_per_servo, const uint8_t* ids,
                        const uint8_t* data, uint8_t servo_count, uint32_t now_us);

  // Safety interlock for everything that can change a servo's registers. Off by default.
  void set_writes_enabled(bool enabled) { writes_enabled_ = enabled; }
  bool writes_enabled() const { return writes_enabled_; }

  // Advances the transaction. Returns kBusy while it runs, its outcome (kOk, kNoReply or
  // kBadReply) exactly once when it ends, and kIdle otherwise. Call on every loop().
  Result poll(uint32_t now_us);

  // The reply of the last transaction that ended with kOk; valid until the next start_*().
  uint8_t reply_status() const { return parser_.status(); }
  const uint8_t* reply_data() const { return parser_.data(); }
  uint8_t reply_length() const { return parser_.data_length(); }

  // About the last transaction; valid until the next start_*().
  // Time from the end of the request to the complete reply (kOk only), in microseconds.
  uint16_t reply_time_us() const { return reply_time_us_; }
  // Valid packets seen in the reply window that were not the reply to this request.
  uint8_t rejected_packets() const { return rejected_packets_; }
  // Bytes thrown away before the request was sent: nothing should be left over normally.
  uint16_t stale_bytes() const { return stale_bytes_; }

 private:
  enum class State : uint8_t { kIdle, kWaitReply, kWaitSent, kWaitQuiet };

  bool transmit(size_t size, bool expect_reply, uint8_t reply_id, uint8_t reply_length,
                uint32_t now_us);

  Stream* port_ = nullptr;
  uint32_t us_per_byte_ = 10;
  bool writes_enabled_ = false;

  int discard_received(uint32_t now_us);

  State state_ = State::kIdle;
  uint32_t start_us_ = 0;    // When the request was handed to the port.
  uint32_t send_us_ = 0;     // Time the request takes on the wire.
  uint32_t timeout_us_ = 0;  // After start_us_: end of the reply window, or of the write.
  uint32_t last_rx_us_ = 0;  // When a received byte was last seen.
  uint32_t quiet_start_us_ = 0;
  Result quiet_result_ = Result::kIdle;  // Outcome to report once the line is silent.
  uint8_t expected_id_ = 0;
  uint8_t expected_length_ = 0;
  uint16_t reply_time_us_ = 0;
  uint8_t rejected_packets_ = 0;
  uint16_t stale_bytes_ = 0;

  uint8_t request_[sts::kMaxPacketSize] = {};
  sts::ReplyParser parser_;
};

}  // namespace hg

#endif  // HG_FIRMWARE_SERVO_BUS_H_
