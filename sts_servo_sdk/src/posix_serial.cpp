#include "sts_servo_sdk/posix_serial.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>

namespace sts {
namespace {

speed_t to_speed(int baudrate) {
  switch (baudrate) {
    case 9600: return B9600;
    case 57600: return B57600;
    case 115200: return B115200;
    case 500000: return B500000;
    case 1000000: return B1000000;
    default: throw std::invalid_argument("unsupported baudrate " + std::to_string(baudrate));
  }
}

std::runtime_error sys_error(const std::string& what) {
  return std::runtime_error(what + ": " + std::strerror(errno));
}

}  // namespace

PosixSerial::PosixSerial(const std::string& device, int baudrate) {
  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) throw sys_error("open " + device);

  termios tty{};
  if (tcgetattr(fd_, &tty) != 0) {
    ::close(fd_);
    throw sys_error("tcgetattr");
  }
  cfmakeraw(&tty);  // no echo, no line editing, 8 data bits
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;
  const speed_t speed = to_speed(baudrate);
  cfsetispeed(&tty, speed);
  cfsetospeed(&tty, speed);
  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    ::close(fd_);
    throw sys_error("tcsetattr");
  }
  tcflush(fd_, TCIOFLUSH);
}

PosixSerial::~PosixSerial() {
  if (fd_ >= 0) ::close(fd_);
}

void PosixSerial::write(const std::vector<uint8_t>& bytes) {
  std::size_t sent = 0;
  while (sent < bytes.size()) {
    const ssize_t n = ::write(fd_, bytes.data() + sent, bytes.size() - sent);
    if (n < 0) {
      if (errno == EAGAIN || errno == EINTR) continue;
      throw sys_error("serial write");
    }
    sent += static_cast<std::size_t>(n);
  }
  tcdrain(fd_);
}

std::size_t PosixSerial::read(uint8_t* out, std::size_t max, std::chrono::milliseconds timeout) {
  pollfd pfd{fd_, POLLIN, 0};
  const int ready = ::poll(&pfd, 1, static_cast<int>(timeout.count()));
  if (ready < 0) {
    if (errno == EINTR) return 0;
    throw sys_error("poll");
  }
  if (ready == 0) return 0;
  const ssize_t n = ::read(fd_, out, max);
  if (n < 0) {
    if (errno == EAGAIN || errno == EINTR) return 0;
    throw sys_error("serial read");
  }
  return static_cast<std::size_t>(n);
}

void PosixSerial::flush_input() { tcflush(fd_, TCIFLUSH); }

}  // namespace sts
