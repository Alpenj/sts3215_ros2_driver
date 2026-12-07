#pragma once

#include <chrono>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

#include "sts_servo_sdk/byte_stream.hpp"
#include "sts_servo_sdk/protocol.hpp"

namespace sts {

struct BusOptions {
  std::chrono::milliseconds reply_timeout{20};
  int retries = 2;  // extra attempts after the first one
};

struct BusStats {
  std::size_t requests = 0;
  std::size_t timeouts = 0;          // attempts with no valid reply before the deadline
  std::size_t checksum_errors = 0;   // corrupted replies skipped by the parser
  std::size_t servo_errors = 0;      // replies whose error byte was non-zero
  std::size_t failures = 0;          // requests that failed after all retries
};

// Request/reply access to servos on one half-duplex bus. Not thread-safe:
// call it from one thread (the driver's control loop).
class ServoBus {
 public:
  explicit ServoBus(ByteStream& stream, BusOptions options = {});

  bool ping(uint8_t id);
  std::optional<std::vector<uint8_t>> read(uint8_t id, uint8_t addr, uint8_t length);
  bool write(uint8_t id, uint8_t addr, const std::vector<uint8_t>& data);

  std::optional<int> read_position(uint8_t id);  // ticks, 0..4095 for one turn
  std::optional<int> read_load(uint8_t id);      // signed raw load
  bool set_torque(uint8_t id, bool on);
  bool set_goal_position(uint8_t id, int ticks);
  // One broadcast packet for all servos; no reply, so no delivery check.
  void sync_goal_positions(const std::map<uint8_t, int>& goals);

  const BusStats& stats() const { return stats_; }

 private:
  std::optional<Packet> transact(const std::vector<uint8_t>& request, uint8_t expect_id);

  ByteStream& stream_;
  BusOptions opt_;
  PacketParser parser_;
  BusStats stats_;
};

}  // namespace sts
