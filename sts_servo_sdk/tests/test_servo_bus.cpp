#include <gtest/gtest.h>

#include "sts_servo_sdk/fake_servo_bus.hpp"
#include "sts_servo_sdk/servo_bus.hpp"

using namespace sts;
using namespace std::chrono_literals;

namespace {

BusOptions fast() { return {5ms, 2}; }

// Adapter that echoes every request back before the servo's reply, like some
// half-duplex USB adapters without direction control.
class EchoingStream : public ByteStream {
 public:
  explicit EchoingStream(FakeServoBus& inner) : inner_(inner) {}
  void write(const std::vector<uint8_t>& bytes) override {
    echo_ = bytes;
    inner_.write(bytes);
  }
  std::size_t read(uint8_t* out, std::size_t max, std::chrono::milliseconds t) override {
    std::size_t n = 0;
    while (!echo_.empty() && n < max) {
      out[n++] = echo_.front();
      echo_.erase(echo_.begin());
    }
    return n + inner_.read(out + n, max - n, t);
  }
  void flush_input() override {
    echo_.clear();
    inner_.flush_input();
  }

 private:
  FakeServoBus& inner_;
  std::vector<uint8_t> echo_;
};

}  // namespace

TEST(ServoBus, PingPresentAndAbsent) {
  FakeServoBus fake({1});
  ServoBus bus(fake, fast());
  EXPECT_TRUE(bus.ping(1));
  EXPECT_FALSE(bus.ping(9));
  EXPECT_EQ(bus.stats().timeouts, 3u);  // first attempt + 2 retries
  EXPECT_EQ(bus.stats().failures, 1u);
}

TEST(ServoBus, ReadsCentrePositionAtStartup) {
  FakeServoBus fake({1});
  ServoBus bus(fake, fast());
  EXPECT_EQ(bus.read_position(1), 2048);
}

TEST(ServoBus, MovesTowardGoalOnlyWithTorque) {
  FakeServoBus fake({1}, 100);
  ServoBus bus(fake, fast());
  ASSERT_TRUE(bus.set_goal_position(1, 2548));
  EXPECT_EQ(bus.read_position(1), 2048);  // torque off: no motion
  ASSERT_TRUE(bus.set_torque(1, true));
  EXPECT_EQ(bus.read_position(1), 2148);
  for (int i = 0; i < 10; ++i) bus.read_position(1);
  EXPECT_EQ(bus.read_position(1), 2548);
  EXPECT_EQ(fake.reg8(1, reg::kMoving), 0);
}

TEST(ServoBus, RetriesAfterDroppedReply) {
  FakeServoBus fake({1});
  ServoBus bus(fake, fast());
  fake.drop_next_replies(1);
  EXPECT_TRUE(bus.ping(1));
  EXPECT_EQ(bus.stats().timeouts, 1u);
  EXPECT_EQ(bus.stats().failures, 0u);
}

TEST(ServoBus, FailsWhenEveryAttemptIsDropped) {
  FakeServoBus fake({1});
  ServoBus bus(fake, fast());
  fake.drop_next_replies(3);
  EXPECT_FALSE(bus.read_position(1));
  EXPECT_EQ(bus.stats().failures, 1u);
  EXPECT_TRUE(bus.read_position(1));  // bus recovers once replies come back
}

TEST(ServoBus, RetriesAfterCorruptedReply) {
  FakeServoBus fake({1});
  ServoBus bus(fake, fast());
  fake.corrupt_next_replies(1);
  EXPECT_EQ(bus.read_position(1), 2048);
  EXPECT_EQ(bus.stats().checksum_errors, 1u);
  EXPECT_EQ(bus.stats().failures, 0u);
}

TEST(ServoBus, OfflineServoStopsAnswering) {
  FakeServoBus fake({1, 2});
  ServoBus bus(fake, fast());
  fake.set_offline(2, true);
  EXPECT_TRUE(bus.ping(1));
  EXPECT_FALSE(bus.ping(2));
  fake.set_offline(2, false);
  EXPECT_TRUE(bus.ping(2));
}

TEST(ServoBus, SyncWriteSetsEveryGoal) {
  FakeServoBus fake({1, 2, 3});
  ServoBus bus(fake, fast());
  bus.sync_goal_positions({{1, 1000}, {2, 3000}, {3, 0}});
  EXPECT_EQ(fake.reg16(1, reg::kGoalPosition), 1000);
  EXPECT_EQ(fake.reg16(2, reg::kGoalPosition), 3000);
  EXPECT_EQ(fake.reg16(3, reg::kGoalPosition), 0);
}

TEST(ServoBus, ReadsNegativeLoad) {
  FakeServoBus fake({1});
  ServoBus bus(fake, fast());
  fake.set_present_load(1, -250);
  EXPECT_EQ(bus.read_load(1), -250);
}

TEST(ServoBus, SkipsEchoOfOwnRequest) {
  FakeServoBus fake({1});
  EchoingStream echoing(fake);
  ServoBus bus(echoing, fast());
  EXPECT_EQ(bus.read_position(1), 2048);
  EXPECT_TRUE(bus.set_torque(1, true));
  EXPECT_EQ(bus.stats().servo_errors, 0u);
  EXPECT_EQ(fake.reg8(1, reg::kTorqueEnable), 1);
}
