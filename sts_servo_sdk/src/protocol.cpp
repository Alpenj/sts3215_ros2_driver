#include "sts_servo_sdk/protocol.hpp"

#include <stdexcept>

namespace sts {

uint8_t checksum(const uint8_t* body, std::size_t n) {
  unsigned sum = 0;
  for (std::size_t i = 0; i < n; ++i) sum += body[i];
  return static_cast<uint8_t>(~sum & 0xFF);
}

std::vector<uint8_t> make_packet(uint8_t id, uint8_t code, const std::vector<uint8_t>& params) {
  if (params.size() > 250) throw std::invalid_argument("too many parameters");
  std::vector<uint8_t> p{0xFF, 0xFF, id, static_cast<uint8_t>(params.size() + 2), code};
  p.insert(p.end(), params.begin(), params.end());
  p.push_back(checksum(p.data() + 2, p.size() - 2));
  return p;
}

std::vector<uint8_t> make_ping(uint8_t id) {
  return make_packet(id, static_cast<uint8_t>(Instruction::Ping), {});
}

std::vector<uint8_t> make_read(uint8_t id, uint8_t addr, uint8_t length) {
  return make_packet(id, static_cast<uint8_t>(Instruction::Read), {addr, length});
}

std::vector<uint8_t> make_write(uint8_t id, uint8_t addr, const std::vector<uint8_t>& data) {
  std::vector<uint8_t> params{addr};
  params.insert(params.end(), data.begin(), data.end());
  return make_packet(id, static_cast<uint8_t>(Instruction::Write), params);
}

std::vector<uint8_t> make_sync_write(uint8_t addr, uint8_t data_len,
                                     const std::vector<std::pair<uint8_t, std::vector<uint8_t>>>& entries) {
  std::vector<uint8_t> params{addr, data_len};
  for (const auto& [id, data] : entries) {
    if (data.size() != data_len) throw std::invalid_argument("sync write entry has wrong length");
    params.push_back(id);
    params.insert(params.end(), data.begin(), data.end());
  }
  return make_packet(kBroadcastId, static_cast<uint8_t>(Instruction::SyncWrite), params);
}

int32_t decode_sign_magnitude(uint32_t raw, int sign_bit) {
  const uint32_t mask = (1u << sign_bit) - 1u;
  const int32_t magnitude = static_cast<int32_t>(raw & mask);
  return (raw & (1u << sign_bit)) ? -magnitude : magnitude;
}

uint32_t encode_sign_magnitude(int32_t value, int sign_bit) {
  const uint32_t mask = (1u << sign_bit) - 1u;
  const uint32_t magnitude = static_cast<uint32_t>(value < 0 ? -value : value);
  if (magnitude > mask) throw std::out_of_range("value does not fit in sign-magnitude field");
  return value < 0 ? (magnitude | (1u << sign_bit)) : magnitude;
}

void PacketParser::feed(const uint8_t* data, std::size_t n) {
  buf_.insert(buf_.end(), data, data + n);
}

std::optional<Packet> PacketParser::next() {
  while (buf_.size() >= 2) {
    // Resynchronise on the 0xFF 0xFF header.
    if (buf_[0] != 0xFF || buf_[1] != 0xFF) {
      buf_.pop_front();
      continue;
    }
    if (buf_.size() < 4) return std::nullopt;
    const uint8_t id = buf_[2];
    const uint8_t len = buf_[3];
    if (id == 0xFF || len < 2) {  // 0xFF 0xFF 0xFF ... : shift by one and retry
      buf_.pop_front();
      continue;
    }
    const std::size_t total = 4u + len;
    if (buf_.size() < total) return std::nullopt;

    std::vector<uint8_t> body(buf_.begin() + 2, buf_.begin() + static_cast<long>(total) - 1);
    const uint8_t expected = checksum(body.data(), body.size());
    if (expected != buf_[total - 1]) {
      ++checksum_errors_;
      buf_.pop_front();  // drop one byte so a real header inside the noise can be found
      continue;
    }
    Packet p;
    p.id = id;
    p.code = buf_[4];
    p.params.assign(buf_.begin() + 5, buf_.begin() + static_cast<long>(total) - 1);
    buf_.erase(buf_.begin(), buf_.begin() + static_cast<long>(total));
    return p;
  }
  return std::nullopt;
}

}  // namespace sts
