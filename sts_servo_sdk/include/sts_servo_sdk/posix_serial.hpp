#pragma once

#include <string>

#include "sts_servo_sdk/byte_stream.hpp"

namespace sts {

// Raw 8N1 serial port on Linux (termios + poll). Not copyable; closes the fd on destruction.
class PosixSerial : public ByteStream {
 public:
  PosixSerial(const std::string& device, int baudrate);
  ~PosixSerial() override;
  PosixSerial(const PosixSerial&) = delete;
  PosixSerial& operator=(const PosixSerial&) = delete;

  void write(const std::vector<uint8_t>& bytes) override;
  std::size_t read(uint8_t* out, std::size_t max, std::chrono::milliseconds timeout) override;
  void flush_input() override;

 private:
  int fd_ = -1;
};

}  // namespace sts
