#include "infantry_aim/serial_port.hpp"

#include <cerrno>
#include <cstring>
#include <stdexcept>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace infantry_aim {
namespace {

speed_t baud_to_speed(int baud_rate) {
  switch (baud_rate) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: throw std::runtime_error("Unsupported UART baud rate");
  }
}

std::runtime_error posix_error(const char* operation) {
  return std::runtime_error(std::string(operation) + ": " + std::strerror(errno));
}

}  // namespace

SerialPort::~SerialPort() {
  if (fd_ >= 0) ::close(fd_);
}

void SerialPort::open(const std::string& device, int baud_rate) {
  if (fd_ >= 0) throw std::runtime_error("Serial port is already open");
  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
  if (fd_ < 0) throw posix_error("open UART");
  termios settings{};
  if (tcgetattr(fd_, &settings) != 0) throw posix_error("tcgetattr");
  cfmakeraw(&settings);
  const speed_t speed = baud_to_speed(baud_rate);
  if (cfsetispeed(&settings, speed) != 0 || cfsetospeed(&settings, speed) != 0) {
    throw posix_error("set UART baud rate");
  }
  settings.c_cflag |= CLOCAL | CREAD;
  settings.c_cflag &= static_cast<tcflag_t>(~CRTSCTS);
  if (tcsetattr(fd_, TCSANOW, &settings) != 0) throw posix_error("tcsetattr");
}

std::size_t SerialPort::read(std::uint8_t* destination, std::size_t capacity, int timeout_ms) {
  pollfd descriptor{fd_, POLLIN, 0};
  const int result = ::poll(&descriptor, 1, timeout_ms);
  if (result < 0) throw posix_error("poll UART");
  if (result == 0) return 0;
  const ssize_t count = ::read(fd_, destination, capacity);
  if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return 0;
  if (count < 0) throw posix_error("read UART");
  return static_cast<std::size_t>(count);
}

void SerialPort::write_all(const std::uint8_t* source, std::size_t size) {
  std::size_t written = 0;
  while (written < size) {
    const ssize_t result = ::write(fd_, source + written, size - written);
    if (result < 0 && errno == EINTR) continue;
    if (result < 0) throw posix_error("write UART");
    written += static_cast<std::size_t>(result);
  }
}

}  // namespace infantry_aim

