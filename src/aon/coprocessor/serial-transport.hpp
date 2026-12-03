#pragma once

#include <string_view>

namespace aon::coprocessor {

class SerialTransport {
 public:
  bool open();
  void close();
  static char readByte();
  bool write(std::string_view bytes) const;

 private:
  int commandFd = -1;
};

}  // namespace aon::coprocessor
