#include "sts_servo_sdk/fake_servo_bus.hpp"

#include <algorithm>

namespace sts {

FakeServoBus::FakeServoBus(std::set<uint8_t> ids, int step_per_read) : step_(step_per_read) {
  for (uint8_t id : ids) {
    auto& m = mem_[id];
    m.fill(0);
    const auto mid = to_le16(2048);  // centre of the 0..4095 range
    m[reg::kPresentPosition] = m[reg::kGoalPosition] = mid[0];
    m[reg::kPresentPosition + 1] = m[reg::kGoalPosition + 1] = mid[1];
    m[reg::kPresentVoltage] = 120;     // 12.0 V
    m[reg::kPresentTemperature] = 30;  // 30 C
  }
}

void FakeServoBus::write(const std::vector<uint8_t>& bytes) {
  std::lock_guard<std::mutex> lk(mu_);
  parser_.feed(bytes.data(), bytes.size());
  while (auto p = parser_.next()) handle(*p);
}

std::size_t FakeServoBus::read(uint8_t* out, std::size_t max, std::chrono::milliseconds) {
  std::lock_guard<std::mutex> lk(mu_);
  const std::size_t n = std::min(max, out_.size());
  for (std::size_t i = 0; i < n; ++i) {
    out[i] = out_.front();
    out_.pop_front();
  }
  return n;  // returns at once; ServoBus enforces its own deadline
}

void FakeServoBus::flush_input() {
  std::lock_guard<std::mutex> lk(mu_);
  out_.clear();
}

void FakeServoBus::drop_next_replies(int n) { std::lock_guard<std::mutex> lk(mu_); drop_ = n; }
void FakeServoBus::corrupt_next_replies(int n) { std::lock_guard<std::mutex> lk(mu_); corrupt_ = n; }

void FakeServoBus::set_offline(uint8_t id, bool offline) {
  std::lock_guard<std::mutex> lk(mu_);
  if (offline) offline_.insert(id); else offline_.erase(id);
}

void FakeServoBus::set_present_load(uint8_t id, int32_t load) {
  std::lock_guard<std::mutex> lk(mu_);
  const auto v = to_le16(static_cast<uint16_t>(encode_sign_magnitude(load, kLoadSignBit)));
  mem_.at(id)[reg::kPresentLoad] = v[0];
  mem_.at(id)[reg::kPresentLoad + 1] = v[1];
}

uint16_t FakeServoBus::reg16(uint8_t id, uint8_t addr) const {
  std::lock_guard<std::mutex> lk(mu_);
  const auto& m = mem_.at(id);
  return from_le16(m[addr], m[addr + 1]);
}

uint8_t FakeServoBus::reg8(uint8_t id, uint8_t addr) const {
  std::lock_guard<std::mutex> lk(mu_);
  return mem_.at(id)[addr];
}

void FakeServoBus::step_motion(uint8_t id) {
  auto& m = mem_[id];
  if (!m[reg::kTorqueEnable]) return;
  const int present = decode_sign_magnitude(from_le16(m[reg::kPresentPosition], m[reg::kPresentPosition + 1]), kPositionSignBit);
  const int goal = decode_sign_magnitude(from_le16(m[reg::kGoalPosition], m[reg::kGoalPosition + 1]), kPositionSignBit);
  const int next = present + std::clamp(goal - present, -step_, step_);
  const auto v = to_le16(static_cast<uint16_t>(encode_sign_magnitude(next, kPositionSignBit)));
  m[reg::kPresentPosition] = v[0];
  m[reg::kPresentPosition + 1] = v[1];
  m[reg::kMoving] = next != goal;
}

void FakeServoBus::handle(const Packet& p) {
  const auto ins = static_cast<Instruction>(p.code);
  if (ins == Instruction::SyncWrite) {  // addr, len, then (id, data...) blocks; no reply
    if (p.params.size() < 2) return;
    const uint8_t addr = p.params[0], len = p.params[1];
    if (addr + len > 256) return;
    for (std::size_t i = 2; i + len < p.params.size(); i += 1u + len) {
      const uint8_t id = p.params[i];
      if (!mem_.count(id) || offline_.count(id)) continue;
      std::copy_n(p.params.begin() + static_cast<long>(i) + 1, len, mem_[id].begin() + addr);
    }
    return;
  }
  if (!mem_.count(p.id) || offline_.count(p.id)) return;  // unknown or offline servo stays silent
  auto& m = mem_[p.id];
  switch (ins) {
    case Instruction::Ping:
      reply(p.id, {});
      break;
    case Instruction::Read: {
      if (p.params.size() != 2) return;
      const uint8_t addr = p.params[0], len = p.params[1];
      if (addr + len > 256) return;
      step_motion(p.id);
      reply(p.id, std::vector<uint8_t>(m.begin() + addr, m.begin() + addr + len));
      break;
    }
    case Instruction::Write: {
      if (p.params.empty() || p.params[0] + p.params.size() - 1 > 256) return;
      std::copy(p.params.begin() + 1, p.params.end(), m.begin() + p.params[0]);
      reply(p.id, {});
      break;
    }
    default:
      break;
  }
}

void FakeServoBus::reply(uint8_t id, const std::vector<uint8_t>& params) {
  if (drop_ > 0) { --drop_; return; }
  auto pkt = make_packet(id, 0x00, params);
  if (corrupt_ > 0) { --corrupt_; pkt.back() ^= 0x5A; }
  out_.insert(out_.end(), pkt.begin(), pkt.end());
}

}  // namespace sts
