#include <gtest/gtest.h>

#include "sts_servo_sdk/protocol.hpp"

using namespace sts;

TEST(Protocol, PingPacketMatchesHandComputedBytes) {
  // ~(0x01 + 0x02 + 0x01) & 0xFF = 0xFB
  EXPECT_EQ(make_ping(1), (std::vector<uint8_t>{0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB}));
}

TEST(Protocol, ReadPacketMatchesHandComputedBytes) {
  // read 2 bytes at 56 (present position): ~(1+4+2+56+2) = ~0x41 = 0xBE
  EXPECT_EQ(make_read(1, reg::kPresentPosition, 2),
            (std::vector<uint8_t>{0xFF, 0xFF, 0x01, 0x04, 0x02, 0x38, 0x02, 0xBE}));
}

TEST(Protocol, SyncWriteLayout) {
  const auto p = make_sync_write(reg::kGoalPosition, 2, {{1, {0x00, 0x08}}, {2, {0xFF, 0x0F}}});
  // header, broadcast id, len = 2 + (addr, len, 2 * (id + 2 data)) = 2 + 8
  ASSERT_EQ(p.size(), 4u + 10u);
  EXPECT_EQ(p[2], kBroadcastId);
  EXPECT_EQ(p[3], 10);
  EXPECT_EQ(p[4], static_cast<uint8_t>(Instruction::SyncWrite));
  EXPECT_EQ((std::vector<uint8_t>(p.begin() + 5, p.end() - 1)),
            (std::vector<uint8_t>{42, 2, 1, 0x00, 0x08, 2, 0xFF, 0x0F}));
  EXPECT_THROW(make_sync_write(42, 2, {{1, {0x00}}}), std::invalid_argument);
}

TEST(Protocol, LittleEndian) {
  EXPECT_EQ(to_le16(0x0800)[0], 0x00);
  EXPECT_EQ(to_le16(0x0800)[1], 0x08);
  EXPECT_EQ(from_le16(0xFF, 0x0F), 4095);
}

TEST(Protocol, SignMagnitude) {
  EXPECT_EQ(decode_sign_magnitude(0x8000 | 100, kPositionSignBit), -100);
  EXPECT_EQ(decode_sign_magnitude(100, kPositionSignBit), 100);
  EXPECT_EQ(encode_sign_magnitude(-100, kPositionSignBit), 0x8000u | 100u);
  EXPECT_EQ(decode_sign_magnitude(0x400 | 5, kLoadSignBit), -5);
  for (int v : {-1023, -1, 0, 1, 1023})
    EXPECT_EQ(decode_sign_magnitude(encode_sign_magnitude(v, kLoadSignBit), kLoadSignBit), v);
  EXPECT_THROW(encode_sign_magnitude(1024, kLoadSignBit), std::out_of_range);
  EXPECT_THROW(encode_sign_magnitude(40000, kPositionSignBit), std::out_of_range);
}

TEST(Parser, PacketSplitAcrossFeeds) {
  const auto pkt = make_packet(3, 0, {0x10, 0x20});
  PacketParser parser;
  parser.feed(pkt.data(), 3);
  EXPECT_FALSE(parser.next());
  parser.feed(pkt.data() + 3, pkt.size() - 3);
  auto p = parser.next();
  ASSERT_TRUE(p);
  EXPECT_EQ(p->id, 3);
  EXPECT_EQ(p->params, (std::vector<uint8_t>{0x10, 0x20}));
  EXPECT_EQ(parser.buffered(), 0u);
}

TEST(Parser, SkipsNoiseAndBadChecksum) {
  auto bad = make_packet(1, 0, {0x01});
  bad.back() ^= 0x5A;
  const auto good = make_packet(2, 0, {0x02});
  std::vector<uint8_t> stream{0x00, 0x13, 0xFF};  // line noise, including a lone 0xFF
  stream.insert(stream.end(), bad.begin(), bad.end());
  stream.insert(stream.end(), good.begin(), good.end());

  PacketParser parser;
  parser.feed(stream.data(), stream.size());
  auto p = parser.next();
  ASSERT_TRUE(p);
  EXPECT_EQ(p->id, 2);
  EXPECT_EQ(parser.checksum_errors(), 1u);
  EXPECT_FALSE(parser.next());
}

TEST(Parser, TwoPacketsInOneFeed) {
  auto a = make_packet(1, 0, {});
  const auto b = make_packet(2, 0, {7});
  a.insert(a.end(), b.begin(), b.end());
  PacketParser parser;
  parser.feed(a.data(), a.size());
  EXPECT_EQ(parser.next()->id, 1);
  EXPECT_EQ(parser.next()->id, 2);
  EXPECT_FALSE(parser.next());
}
