// Command-line tool for STS3215 servos.
//   sts_cli [--port DEV] [--baud N] [--fake] scan [max_id]
//   sts_cli ... ping <id>
//   sts_cli ... read <id>
//   sts_cli ... torque <id> on|off
//   sts_cli ... move <id> <ticks>
// --fake runs against an in-memory bus with servos 1..6, so it works without hardware.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "sts_servo_sdk/fake_servo_bus.hpp"
#include "sts_servo_sdk/posix_serial.hpp"
#include "sts_servo_sdk/servo_bus.hpp"

namespace {

int usage() {
  std::fprintf(stderr,
               "usage: sts_cli [--port DEV] [--baud N] [--fake] <command>\n"
               "  scan [max_id]        ping IDs 0..max_id (default 20)\n"
               "  ping <id>\n"
               "  read <id>            position, load, voltage, temperature\n"
               "  torque <id> on|off\n"
               "  move <id> <ticks>    torque on, go to ticks (0..4095), wait up to 3 s\n");
  return 2;
}

int to_id(const std::string& s) {
  const int v = std::atoi(s.c_str());
  if (v < 0 || v > 253) {
    std::fprintf(stderr, "id must be 0..253\n");
    std::exit(2);
  }
  return v;
}

}  // namespace

int main(int argc, char** argv) {
  std::string port = "/dev/ttyACM0";
  int baud = 1000000;
  bool fake = false;
  std::vector<std::string> args;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--port" && i + 1 < argc) port = argv[++i];
    else if (a == "--baud" && i + 1 < argc) baud = std::atoi(argv[++i]);
    else if (a == "--fake") fake = true;
    else args.push_back(a);
  }
  if (args.empty()) return usage();

  std::unique_ptr<sts::ByteStream> stream;
  try {
    if (fake) stream = std::make_unique<sts::FakeServoBus>(std::set<uint8_t>{1, 2, 3, 4, 5, 6});
    else stream = std::make_unique<sts::PosixSerial>(port, baud);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "cannot open %s: %s\n", port.c_str(), e.what());
    return 1;
  }
  sts::ServoBus bus(*stream);
  const std::string& cmd = args[0];

  if (cmd == "scan") {
    const int max_id = args.size() > 1 ? to_id(args[1]) : 20;
    sts::ServoBus quick(*stream, {std::chrono::milliseconds(10), 0});
    for (int id = 0; id <= max_id; ++id)
      if (quick.ping(static_cast<uint8_t>(id))) std::printf("found id %d\n", id);
    return 0;
  }
  if (args.size() < 2) return usage();
  const auto id = static_cast<uint8_t>(to_id(args[1]));

  if (cmd == "ping") {
    const bool ok = bus.ping(id);
    std::printf("id %d: %s\n", id, ok ? "ok" : "no reply");
    return ok ? 0 : 1;
  }
  if (cmd == "read") {
    const auto pos = bus.read_position(id);
    const auto load = bus.read_load(id);
    const auto vt = bus.read(id, sts::reg::kPresentVoltage, 2);  // voltage and temperature are adjacent
    if (!pos || !load || !vt) {
      std::fprintf(stderr, "id %d: read failed\n", id);
      return 1;
    }
    std::printf("id %d: position %d  load %d  voltage %.1f V  temperature %d C\n", id, *pos, *load,
                (*vt)[0] / 10.0, (*vt)[1]);
    return 0;
  }
  if (cmd == "torque" && args.size() > 2) {
    const bool on = args[2] == "on";
    const bool ok = bus.set_torque(id, on);
    std::printf("id %d: torque %s %s\n", id, on ? "on" : "off", ok ? "ok" : "failed");
    return ok ? 0 : 1;
  }
  if (cmd == "move" && args.size() > 2) {
    const int goal = std::atoi(args[2].c_str());
    if (goal < 0 || goal > 4095) {
      std::fprintf(stderr, "ticks must be 0..4095\n");
      return 2;
    }
    if (!bus.set_torque(id, true) || !bus.set_goal_position(id, goal)) {
      std::fprintf(stderr, "id %d: command failed\n", id);
      return 1;
    }
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < deadline) {
      const auto pos = bus.read_position(id);
      if (pos) std::printf("id %d: position %d\n", id, *pos);
      if (pos && std::abs(*pos - goal) <= 10) return 0;
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    std::fprintf(stderr, "id %d: did not reach %d within 3 s\n", id, goal);
    return 1;
  }
  return usage();
}
