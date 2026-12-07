// Feetech STS-series (STS3215) half-duplex serial protocol.
//
// Packet layout (instruction and status packets share it):
//   0xFF 0xFF | ID | LEN | CODE | PARAM_0 .. PARAM_{N-1} | CHECKSUM
//   LEN      = N + 2  (CODE + CHECKSUM)
//   CODE     = instruction (host -> servo) or error flags (servo -> host)
//   CHECKSUM = ~(ID + LEN + CODE + sum(PARAM)) & 0xFF
// Multi-byte registers are little-endian on the STS/SMS series.
// Register addresses follow the STS3215 control table used by LeRobot
// (src/lerobot/motors/feetech/tables.py).
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <utility>
#include <vector>

namespace sts {

enum class Instruction : uint8_t {
  Ping = 0x01,
  Read = 0x02,
  Write = 0x03,
  RegWrite = 0x04,
  Action = 0x05,
  SyncWrite = 0x83,
};

namespace reg {
constexpr uint8_t kTorqueEnable = 40;        // 1 byte
constexpr uint8_t kAcceleration = 41;        // 1 byte
constexpr uint8_t kGoalPosition = 42;        // 2 bytes, sign bit 15
constexpr uint8_t kPresentPosition = 56;     // 2 bytes, sign bit 15
constexpr uint8_t kPresentVelocity = 58;     // 2 bytes, sign bit 15
constexpr uint8_t kPresentLoad = 60;         // 2 bytes, sign bit 10
constexpr uint8_t kPresentVoltage = 62;      // 1 byte, 0.1 V
constexpr uint8_t kPresentTemperature = 63;  // 1 byte, deg C
constexpr uint8_t kMoving = 66;              // 1 byte
}  // namespace reg

constexpr uint8_t kBroadcastId = 0xFE;
constexpr int kPositionSignBit = 15;
constexpr int kLoadSignBit = 10;

// Checksum over ID, LEN, CODE and parameters (everything after the 0xFF 0xFF header).
uint8_t checksum(const uint8_t* body, std::size_t n);

std::vector<uint8_t> make_packet(uint8_t id, uint8_t code, const std::vector<uint8_t>& params);
std::vector<uint8_t> make_ping(uint8_t id);
std::vector<uint8_t> make_read(uint8_t id, uint8_t addr, uint8_t length);
std::vector<uint8_t> make_write(uint8_t id, uint8_t addr, const std::vector<uint8_t>& data);
// One packet that writes `data_len` bytes at `addr` on several servos. Servos do not reply.
std::vector<uint8_t> make_sync_write(uint8_t addr, uint8_t data_len,
                                     const std::vector<std::pair<uint8_t, std::vector<uint8_t>>>& entries);

inline std::array<uint8_t, 2> to_le16(uint16_t v) {
  return {static_cast<uint8_t>(v & 0xFF), static_cast<uint8_t>(v >> 8)};
}
inline uint16_t from_le16(uint8_t lo, uint8_t hi) {
  return static_cast<uint16_t>(lo | (hi << 8));
}

// Sign-magnitude: bit `sign_bit` is the sign, lower bits are the magnitude.
int32_t decode_sign_magnitude(uint32_t raw, int sign_bit);
uint32_t encode_sign_magnitude(int32_t value, int sign_bit);

struct Packet {
  uint8_t id = 0;
  uint8_t code = 0;  // error flags in a status packet, instruction in an instruction packet
  std::vector<uint8_t> params;
};

// Incremental parser: feed bytes as they arrive (possibly split or with line noise),
// take complete packets out with next(). Bad checksums are counted and skipped.
class PacketParser {
 public:
  void feed(const uint8_t* data, std::size_t n);
  std::optional<Packet> next();
  std::size_t checksum_errors() const { return checksum_errors_; }
  std::size_t buffered() const { return buf_.size(); }
  void clear() { buf_.clear(); }

 private:
  std::deque<uint8_t> buf_;
  std::size_t checksum_errors_ = 0;
};

}  // namespace sts
