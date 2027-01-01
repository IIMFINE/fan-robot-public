#include "fan_robot_hal/serial.hpp"
#include "fan_robot_hal/hardware.hpp"
#include <pty.h>
#include <unistd.h>
#include <iostream>

using namespace fan_robot_hal;
using namespace std::chrono_literals;
#define CHECK(x) do { if (!(x)) throw std::runtime_error("check failed: " #x); } while (false)
template<class F> void rejects(F f) {
  bool rejected = false;
  try { f(); } catch (const std::exception &) { rejected = true; }
  CHECK(rejected);
}
struct PseudoTerminal {
  int master{-1}, slave{-1};
  char path[128]{};
  PseudoTerminal() {
    if (openpty(&master, &slave, path, nullptr, nullptr) < 0) throw std::runtime_error("openpty");
  }
  ~PseudoTerminal() { if (master >= 0) ::close(master); if (slave >= 0) ::close(slave); }
};
int main() {
  try {
    PseudoTerminal tty;
    SerialPort port;
    port.open(tty.path, 115200);
    SerialPort competing;
    rejects([&] { competing.open(tty.path, 115200); });
    const Bytes expected{1, 2, 3, 4};
    port.write_all(expected.data(), expected.size(), Clock::now() + 100ms);
    std::array<std::uint8_t, 4> received{};
    CHECK(::read(tty.master, received.data(), received.size()) == 4);
    CHECK(Bytes(received.begin(), received.end()) == expected);
    CHECK(::write(tty.master, expected.data(), expected.size()) == 4);
    CHECK(port.read_some(received.data(), received.size(), Clock::now() + 100ms) == 4);
    const auto before = Clock::now();
    CHECK(port.read_some(received.data(), received.size(), before + 5ms) == 0);
    CHECK(Clock::now() - before < 100ms);
    Bytes oversized(1024 * 1024, 7);
    rejects([&] { port.write_all(oversized.data(), oversized.size(), Clock::now() + 5ms); });
    port.close();

    // A failed SDK probe must release exclusive access and its descriptor.
    PseudoTerminal servo_tty;
    auto config = parse_hal_config(load_config("fan_robot_hal"));
    config.servo_device = servo_tty.path;
    config.zero_calibrated = true;
    auto hardware = make_hardware(config);
    CHECK(!hardware->is_mock());
    rejects([&] { hardware->servos().open(); });
    SerialPort reopened;
    reopened.open(servo_tty.path, 1000000);
    reopened.close();

    // Real ESP32 backend, synthetic serial port, known firmware protocol sample.
    PseudoTerminal fan_tty;
    config.fan_device = fan_tty.path;
    hardware = make_hardware(config);
    auto &fans = hardware->fans();
    fans.open();
    fans.write({0, 0.5F, 1});
    std::array<std::uint8_t, 18> frame{};
    CHECK(::read(fan_tty.master, frame.data(), frame.size()) == 18);
    const Bytes reference{0xa5,0x5a,0x0d,0x01,0,0,0,0,0,0,0,0x3f,0,0,0x80,0x3f,0x95,0x34};
    CHECK(Bytes(frame.begin(), frame.end()) == reference);
    fans.close();

    PseudoTerminal gone;
    port.open(gone.path, 115200);
    ::close(gone.master);
    gone.master = -1;
    rejects([&] { port.write_all(expected.data(), expected.size(), Clock::now() + 20ms); });
    std::cout << "Serial: bounded I/O, disconnect, SDK cleanup and ESP32 frame checks passed\n";
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
