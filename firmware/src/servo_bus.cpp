// SPDX-License-Identifier: Apache-2.0
//
// Feetech servo bus transactions. Behaviour and guarantees: servo_bus.h.

#include "servo_bus.h"

namespace hg {

namespace {

// The reply window: time allowed for the complete reply after the request has been sent. A
// servo waits for its return delay (register 7, up to 0.5 ms) before it answers, and the reply
// to the 31-byte read takes 0.37 ms on the wire. 2 ms leaves over 1 ms for a busy servo.
constexpr uint32_t kReplyTimeoutUs = 2000;
// Extra time after a request that has no reply (sync write) before the bus is free again.
constexpr uint32_t kNoReplySettleUs = 200;
// The line counts as silent when nothing has arrived for this long (15 byte times) ...
constexpr uint32_t kQuietUs = 150;
// ... and the wait for silence is given up after this long, so noise cannot hold the bus.
constexpr uint32_t kMaxQuietWaitUs = 2000;
// Bounds on the work done in one call. The port's receive buffer is far smaller than either.
constexpr int kMaxDrainBytes = 256;
constexpr int kMaxBytesPerPoll = 128;

}  // namespace

void ServoBus::begin(Stream& port, uint32_t baud) {
  port_ = &port;
  // 10 bits per byte (8N1), rounded up.
  us_per_byte_ = baud > 0 ? (10000000u + baud - 1) / baud : 10;
  state_ = State::kIdle;
}

bool ServoBus::start_ping(uint8_t id, uint32_t now_us) {
  if (busy()) return false;
  return transmit(sts::build_ping(id, request_, sizeof(request_)), true, id, 0, now_us);
}

bool ServoBus::start_read(uint8_t id, uint8_t address, uint8_t count, uint32_t now_us) {
  if (busy()) return false;
  return transmit(sts::build_read(id, address, count, request_, sizeof(request_)), true, id, count,
                  now_us);
}

bool ServoBus::start_write(uint8_t id, uint8_t address, const uint8_t* data, uint8_t count,
                           uint32_t now_us) {
  if (!writes_enabled_ || busy()) return false;
  if (!sts::is_allowed_write(address, count, data)) return false;
  return transmit(sts::build_write(id, address, data, count, request_, sizeof(request_)), true, id,
                  0, now_us);
}

bool ServoBus::start_sync_write(uint8_t address, uint8_t bytes_per_servo, const uint8_t* ids,
                                const uint8_t* data, uint8_t servo_count, uint32_t now_us) {
  if (!writes_enabled_ || busy() || data == nullptr) return false;
  for (uint8_t i = 0; i < servo_count; ++i) {
    const uint8_t* servo_data = data + static_cast<size_t>(i) * bytes_per_servo;
    if (!sts::is_allowed_write(address, bytes_per_servo, servo_data)) return false;
  }
  return transmit(sts::build_sync_write(address, bytes_per_servo, ids, data, servo_count, request_,
                                        sizeof(request_)),
                  false, 0, 0, now_us);
}

// Reads and throws away what has been received. Returns the number of bytes.
int ServoBus::discard_received(uint32_t now_us) {
  int count = 0;
  while (count < kMaxDrainBytes && port_->available() > 0) {
    if (port_->read() < 0) break;
    ++count;
  }
  if (count > 0) last_rx_us_ = now_us;
  return count;
}

// Sends request_[0 .. size). `size` is 0 when the builder rejected the arguments.
bool ServoBus::transmit(size_t size, bool expect_reply, uint8_t reply_id, uint8_t reply_length,
                        uint32_t now_us) {
  if (port_ == nullptr || size == 0) return false;

  // Nothing received before this request can be its reply. Normally there is nothing here: a
  // late reply and the echo of a sync write are discarded before the bus becomes free.
  stale_bytes_ = static_cast<uint16_t>(discard_received(now_us));

  // write() waits when the transmit buffer is full, so only send what fits right now.
  if (port_->availableForWrite() < static_cast<int>(size)) return false;
  port_->write(request_, size);

  parser_.begin(request_, size);
  expected_id_ = reply_id;
  expected_length_ = reply_length;
  reply_time_us_ = 0;
  rejected_packets_ = 0;
  start_us_ = now_us;
  send_us_ = static_cast<uint32_t>(size) * us_per_byte_;
  timeout_us_ = send_us_ + (expect_reply ? kReplyTimeoutUs : kNoReplySettleUs);
  last_rx_us_ = now_us;
  state_ = expect_reply ? State::kWaitReply : State::kWaitSent;
  return true;
}

ServoBus::Result ServoBus::poll(uint32_t now_us) {
  if (state_ == State::kIdle) return Result::kIdle;

  if (state_ == State::kWaitReply) {
    // Bytes already received are parsed before the time is checked, so a reply that arrived
    // in time still counts when loop() was late.
    for (int i = 0; i < kMaxBytesPerPoll && port_->available() > 0; ++i) {
      const int c = port_->read();
      if (c < 0) break;
      last_rx_us_ = now_us;
      if (!parser_.feed(static_cast<uint8_t>(c))) continue;
      // A complete packet that is not the echo of the request. It is the reply only if it
      // comes from the servo that was asked and carries the number of bytes asked for.
      if (parser_.id() == expected_id_ && parser_.data_length() == expected_length_) {
        const uint32_t elapsed = now_us - start_us_;  // Wrap-safe (unsigned).
        const uint32_t reply_time = elapsed > send_us_ ? elapsed - send_us_ : 0;
        reply_time_us_ = reply_time > 0xFFFF ? 0xFFFF : static_cast<uint16_t>(reply_time);
        state_ = State::kIdle;
        return Result::kOk;
      }
      if (rejected_packets_ < 0xFF) ++rejected_packets_;  // Keep listening for the right one.
    }
    if (now_us - start_us_ < timeout_us_) return Result::kBusy;
    // The reply window is over. The servo may still answer late, or be in the middle of its
    // answer: the line has to be seen silent, from now on, before the bus is free.
    quiet_result_ = rejected_packets_ > 0 ? Result::kBadReply : Result::kNoReply;
    quiet_start_us_ = now_us;
    last_rx_us_ = now_us;
    state_ = State::kWaitQuiet;
  } else if (state_ == State::kWaitSent) {
    discard_received(now_us);  // The echo of the request.
    if (now_us - start_us_ < timeout_us_) return Result::kBusy;
    quiet_result_ = Result::kOk;
    quiet_start_us_ = now_us;
    state_ = State::kWaitQuiet;
  }

  // State::kWaitQuiet: everything that still arrives is discarded.
  discard_received(now_us);
  const bool silent = now_us - last_rx_us_ >= kQuietUs;
  if (!silent && now_us - quiet_start_us_ < kMaxQuietWaitUs) return Result::kBusy;
  state_ = State::kIdle;
  return quiet_result_;
}

}  // namespace hg
