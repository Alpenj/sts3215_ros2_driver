#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace sts {

// Transport seen by ServoBus. PosixSerial talks to a real USB adapter,
// FakeServoBus emulates servos in memory for tests and demos.
class ByteStream {
 public:
  virtual ~ByteStream() = default;
  virtual void write(const std::vector<uint8_t>& bytes) = 0;
  // Reads up to `max` bytes, waiting at most `timeout`. Returns the number read (0 on timeout).
  virtual std::size_t read(uint8_t* out, std::size_t max, std::chrono::milliseconds timeout) = 0;
  // Drops bytes that arrived before the next request (stale replies, echo, noise).
  virtual void flush_input() = 0;
};

}  // namespace sts
