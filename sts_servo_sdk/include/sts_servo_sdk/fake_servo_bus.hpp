#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <set>

#include "sts_servo_sdk/byte_stream.hpp"
#include "sts_servo_sdk/protocol.hpp"

namespace sts {

// In-memory emulation of STS servos on one bus. It answers PING, READ, WRITE and
// SYNC_WRITE like a servo would, moves the present position toward the goal while
// torque is on, and can inject faults (dropped or corrupted replies, offline servos).
// It is a test double: timing, current and mechanics of a real STS3215 are not modelled.
class FakeServoBus : public ByteStream {
 public:
  explicit FakeServoBus(std::set<uint8_t> ids, int step_per_read = 40);

  void write(const std::vector<uint8_t>& bytes) override;
  std::size_t read(uint8_t* out, std::size_t max, std::chrono::milliseconds timeout) override;
  void flush_input() override;

  // Fault injection and inspection.
  void drop_next_replies(int n);
  void corrupt_next_replies(int n);
  void set_offline(uint8_t id, bool offline);
  void set_present_load(uint8_t id, int32_t load);
  uint16_t reg16(uint8_t id, uint8_t addr) const;
  uint8_t reg8(uint8_t id, uint8_t addr) const;

 private:
  void handle(const Packet& p);
  void reply(uint8_t id, const std::vector<uint8_t>& params);
  void step_motion(uint8_t id);

  mutable std::mutex mu_;
  std::map<uint8_t, std::array<uint8_t, 256>> mem_;
  std::set<uint8_t> offline_;
  std::deque<uint8_t> out_;
  PacketParser parser_;
  int step_;
  int drop_ = 0;
  int corrupt_ = 0;
};

}  // namespace sts
