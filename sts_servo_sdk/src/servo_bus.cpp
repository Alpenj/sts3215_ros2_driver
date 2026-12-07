#include "sts_servo_sdk/servo_bus.hpp"

#include <thread>

namespace sts {

ServoBus::ServoBus(ByteStream& stream, BusOptions options) : stream_(stream), opt_(options) {}

std::optional<Packet> ServoBus::transact(const std::vector<uint8_t>& request, uint8_t expect_id) {
  ++stats_.requests;
  // Some half-duplex adapters echo the request back. The echo carries the same ID,
  // so recognise it by its instruction code and parameters and skip it.
  PacketParser req_parser;
  req_parser.feed(request.data(), request.size());
  const auto echo = req_parser.next();

  for (int attempt = 0; attempt <= opt_.retries; ++attempt) {
    stream_.flush_input();
    parser_.clear();
    const std::size_t bad_before = parser_.checksum_errors();
    stream_.write(request);

    const auto deadline = std::chrono::steady_clock::now() + opt_.reply_timeout;
    uint8_t buf[64];
    while (std::chrono::steady_clock::now() < deadline) {
      const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
      const std::size_t n = stream_.read(buf, sizeof(buf), left);
      if (n == 0) {
        std::this_thread::sleep_for(std::chrono::microseconds(200));
        continue;
      }
      parser_.feed(buf, n);
      while (auto p = parser_.next()) {
        if (p->id != expect_id) continue;  // reply meant for another servo
        if (echo && p->code == echo->code && p->params == echo->params) continue;
        stats_.checksum_errors += parser_.checksum_errors() - bad_before;
        if (p->code != 0) ++stats_.servo_errors;
        return p;
      }
    }
    stats_.checksum_errors += parser_.checksum_errors() - bad_before;
    ++stats_.timeouts;
  }
  ++stats_.failures;
  return std::nullopt;
}

bool ServoBus::ping(uint8_t id) { return transact(make_ping(id), id).has_value(); }

std::optional<std::vector<uint8_t>> ServoBus::read(uint8_t id, uint8_t addr, uint8_t length) {
  auto p = transact(make_read(id, addr, length), id);
  if (!p || p->params.size() != length) return std::nullopt;
  return p->params;
}

bool ServoBus::write(uint8_t id, uint8_t addr, const std::vector<uint8_t>& data) {
  auto p = transact(make_write(id, addr, data), id);
  return p && p->code == 0;
}

std::optional<int> ServoBus::read_position(uint8_t id) {
  auto d = read(id, reg::kPresentPosition, 2);
  if (!d) return std::nullopt;
  return decode_sign_magnitude(from_le16((*d)[0], (*d)[1]), kPositionSignBit);
}

std::optional<int> ServoBus::read_load(uint8_t id) {
  auto d = read(id, reg::kPresentLoad, 2);
  if (!d) return std::nullopt;
  return decode_sign_magnitude(from_le16((*d)[0], (*d)[1]), kLoadSignBit);
}

bool ServoBus::set_torque(uint8_t id, bool on) {
  return write(id, reg::kTorqueEnable, {static_cast<uint8_t>(on ? 1 : 0)});
}

bool ServoBus::set_goal_position(uint8_t id, int ticks) {
  const auto v = to_le16(static_cast<uint16_t>(encode_sign_magnitude(ticks, kPositionSignBit)));
  return write(id, reg::kGoalPosition, {v[0], v[1]});
}

void ServoBus::sync_goal_positions(const std::map<uint8_t, int>& goals) {
  std::vector<std::pair<uint8_t, std::vector<uint8_t>>> entries;
  for (const auto& [id, ticks] : goals) {
    const auto v = to_le16(static_cast<uint16_t>(encode_sign_magnitude(ticks, kPositionSignBit)));
    entries.push_back({id, {v[0], v[1]}});
  }
  ++stats_.requests;
  stream_.write(make_sync_write(reg::kGoalPosition, 2, entries));
}

}  // namespace sts
