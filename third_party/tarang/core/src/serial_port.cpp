#include "tarang/serial_port.hpp"

#include "tarang/errors.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <poll.h>
#include <stdexcept>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>
#include <utility>

namespace tarang {
namespace {

speed_t speed_constant(int baud_rate) {
  switch (baud_rate) {
    case 1200: return B1200;
    case 2400: return B2400;
    case 4800: return B4800;
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    default: throw std::invalid_argument("unsupported UART baud rate " + std::to_string(baud_rate));
  }
}

TransportError os_error(const std::string& what, const std::string& path) {
  return TransportError(what + " " + path + ": " + std::strerror(errno));
}

}  // namespace

SerialPort::SerialPort(std::string path, int baud_rate) : path_(std::move(path)), baud_rate_(baud_rate) {
  if (path_.empty()) throw std::invalid_argument("serial port path cannot be empty");
  static_cast<void>(speed_constant(baud_rate_));
}

SerialPort::~SerialPort() { close(); }

void SerialPort::open() {
  if (is_open()) return;
  // O_NONBLOCK avoids hanging on modem-control lines during open().
  fd_ = ::open(path_.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC | O_NONBLOCK);
  if (fd_ < 0) {
    const auto error = os_error("cannot open", path_);
    if (errno == EACCES) {
      throw TransportError(std::string(error.what()) + " (is the user in the 'dialout' group?)");
    }
    throw error;
  }
  try {
    // Refuse to share the port with another program (e.g. a second TUI instance).
    if (::ioctl(fd_, TIOCEXCL) != 0) throw os_error("cannot lock", path_);
    const int flags = ::fcntl(fd_, F_GETFL);
    if (flags < 0 || ::fcntl(fd_, F_SETFL, flags & ~O_NONBLOCK) != 0) {
      throw os_error("cannot set blocking mode on", path_);
    }
    configure();
    flush_input();
  } catch (...) {
    close();
    throw;
  }
}

void SerialPort::configure() {
  termios tty{};
  if (::tcgetattr(fd_, &tty) != 0) throw os_error("cannot read settings of", path_);
  ::cfmakeraw(&tty);
  const auto speed = speed_constant(baud_rate_);
  if (::cfsetispeed(&tty, speed) != 0 || ::cfsetospeed(&tty, speed) != 0) {
    throw os_error("cannot set baud rate on", path_);
  }
  tty.c_cflag |= CLOCAL | CREAD | CS8;
  tty.c_cflag &= ~(PARENB | CSTOPB | CRTSCTS);
  tty.c_iflag &= ~(IXON | IXOFF | IXANY);
  tty.c_cc[VMIN] = 0;  // reads return immediately; timing is handled with poll()
  tty.c_cc[VTIME] = 0;
  if (::tcsetattr(fd_, TCSANOW, &tty) != 0) throw os_error("cannot apply settings to", path_);
}

void SerialPort::close() noexcept {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

void SerialPort::set_baud_rate(int baud_rate) {
  static_cast<void>(speed_constant(baud_rate));
  baud_rate_ = baud_rate;
  if (is_open()) {
    ::tcdrain(fd_);
    configure();
    flush_input();
  }
}

void SerialPort::write(const Bytes& bytes) {
  if (!is_open()) throw TransportError("cannot write: " + path_ + " is closed");
  std::size_t offset = 0;
  while (offset < bytes.size()) {
    const auto n = ::write(fd_, bytes.data() + offset, bytes.size() - offset);
    if (n < 0) {
      if (errno == EINTR) continue;
      throw os_error("write failed on", path_);
    }
    offset += static_cast<std::size_t>(n);
  }
  if (::tcdrain(fd_) != 0 && errno != EINTR) throw os_error("drain failed on", path_);
}

Bytes SerialPort::read_some(std::chrono::milliseconds timeout) {
  if (!is_open()) throw TransportError("cannot read: " + path_ + " is closed");
  pollfd pfd{fd_, POLLIN, 0};
  const int ready = ::poll(&pfd, 1, static_cast<int>(timeout.count()));
  if (ready < 0) {
    if (errno == EINTR) return {};
    throw os_error("poll failed on", path_);
  }
  if (ready == 0) return {};
  if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0) {
    throw TransportError(path_ + " disconnected (adapter unplugged?)");
  }
  Bytes buffer(512);
  const auto n = ::read(fd_, buffer.data(), buffer.size());
  if (n < 0) {
    if (errno == EINTR || errno == EAGAIN) return {};
    throw os_error("read failed on", path_);
  }
  if (n == 0) {
    // poll() reported readable but nothing arrived: the device went away.
    throw TransportError(path_ + " disconnected (adapter unplugged?)");
  }
  buffer.resize(static_cast<std::size_t>(n));
  return buffer;
}

void SerialPort::flush_input() {
  if (!is_open()) throw TransportError("cannot flush: " + path_ + " is closed");
  if (::tcflush(fd_, TCIFLUSH) != 0) throw os_error("flush failed on", path_);
}

std::vector<std::string> SerialPort::list_ports() {
  namespace fs = std::filesystem;
  std::vector<std::string> ports;
  std::error_code ec;
  for (const auto& entry : fs::directory_iterator("/dev", ec)) {
    const auto name = entry.path().filename().string();
    if (name.rfind("ttyUSB", 0) == 0 || name.rfind("ttyACM", 0) == 0 ||
        name.rfind("tty.usbserial", 0) == 0 || name.rfind("cu.usbserial", 0) == 0) {
      ports.push_back(entry.path().string());
    }
  }
  std::sort(ports.begin(), ports.end());
  return ports;
}

}  // namespace tarang
