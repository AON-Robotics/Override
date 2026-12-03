#include "serial-transport.hpp"

#include <cstdint>
#include <cstdio>
#include <fcntl.h>
#include <unistd.h>

#include "pros/apix.h"
#include "pros/rtos.hpp"

ENABLE_BANNER(false)

namespace aon::coprocessor {

bool SerialTransport::open() {
  commandFd = ::open("/ser/copr", O_WRONLY);
  if (commandFd < 0) return false;

  // COBS is global. Silence application stdout before enabling raw output.
  constexpr std::uintptr_t kStdoutStream = 0x74756f73;  // "sout", little endian
  if (pros::c::fdctl(commandFd, SERCTL_ACTIVATE, nullptr) == 0 &&
      pros::c::serctl(SERCTL_DEACTIVATE, reinterpret_cast<void*>(kStdoutStream)) == 0 &&
      pros::c::serctl(SERCTL_DISABLE_COBS, nullptr) == 0) {
    return true;
  }

  close();
  return false;
}

void SerialTransport::close() {
  ::close(commandFd);
  commandFd = -1;
}

char SerialTransport::readByte() {
  while (true) {
    const int byte = std::fgetc(stdin);
    if (byte != EOF) return static_cast<char>(byte);
    std::clearerr(stdin);
    pros::delay(10);
  }
}

bool SerialTransport::write(std::string_view bytes) const {
  // PROS 4.2.2 does not retain SERCTL_NOBLKWRITE. The transmit task is the
  // sole writer and may wait here. Each frame goes through one write call.
  return ::write(commandFd, bytes.data(), bytes.size()) == static_cast<ssize_t>(bytes.size());
}

}  // namespace aon::coprocessor
