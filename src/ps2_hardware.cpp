#include "ps2_driver/ps2_hardware.h"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <linux/joystick.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <termios.h>
#include <unistd.h>

namespace ps2_driver
{

uint64_t steadyNowUs()
{
  const auto now = std::chrono::steady_clock::now().time_since_epoch();
  return static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(now).count());
}

// -----------------------------------------------------------------------------
// LinuxJoyHardware
// -----------------------------------------------------------------------------

LinuxJoyHardware::LinuxJoyHardware(const std::string& device_path)
  : device_path_(device_path),
    fd_(-1),
    num_axes_(0),
    num_buttons_(0),
    device_name_("unknown")
{
}

LinuxJoyHardware::~LinuxJoyHardware()
{
  close();
}

bool LinuxJoyHardware::open()
{
  close();

  fd_ = ::open(device_path_.c_str(), O_RDONLY | O_NONBLOCK);
  if (fd_ < 0)
  {
    last_error_ = "Failed to open " + device_path_ + ": " + std::strerror(errno);
    return false;
  }

  uint8_t axes = 0;
  uint8_t buttons = 0;
  char name[128] = {0};

  if (::ioctl(fd_, JSIOCGAXES, &axes) < 0 || ::ioctl(fd_, JSIOCGBUTTONS, &buttons) < 0)
  {
    last_error_ = "ioctl failed on " + device_path_ + ": " + std::strerror(errno);
    close();
    return false;
  }

  if (::ioctl(fd_, JSIOCGNAME(sizeof(name)), name) >= 0)
  {
    device_name_ = std::string(name);
  }
  else
  {
    device_name_ = "Linux Joystick";
  }

  num_axes_ = axes;
  num_buttons_ = buttons;
  last_error_.clear();
  return true;
}

void LinuxJoyHardware::close()
{
  if (fd_ >= 0)
  {
    ::close(fd_);
    fd_ = -1;
  }
  num_axes_ = 0;
  num_buttons_ = 0;
}

bool LinuxJoyHardware::isOpen() const
{
  return fd_ >= 0;
}

bool LinuxJoyHardware::checkConnected()
{
  if (fd_ < 0)
  {
    return false;
  }

  struct stat st;
  if (::stat(device_path_.c_str(), &st) != 0)
  {
    last_error_ = "Device node disappeared: " + device_path_;
    close();
    return false;
  }

  uint8_t axes = 0;
  if (::ioctl(fd_, JSIOCGAXES, &axes) < 0)
  {
    last_error_ = "Device ioctl check failed: " + std::string(std::strerror(errno));
    close();
    return false;
  }

  return true;
}

ReadResult LinuxJoyHardware::readPacket(HardwarePacket& out_packet)
{
  if (fd_ < 0)
  {
    last_error_ = "Device not open";
    return ReadResult::DISCONNECTED;
  }

  out_packet.format = PacketFormat::LINUX_JS_EVENTS;
  out_packet.js_events.clear();
  out_packet.raw_bytes.clear();
  out_packet.timestamp_us = steadyNowUs();

  struct js_event ev;
  while (true)
  {
    const ssize_t bytes = ::read(fd_, &ev, sizeof(ev));
    if (bytes == static_cast<ssize_t>(sizeof(ev)))
    {
      JsEventData item;
      item.is_init = (ev.type & JS_EVENT_INIT) != 0;
      const uint8_t base_type = static_cast<uint8_t>(ev.type & ~JS_EVENT_INIT);
      if (base_type == JS_EVENT_AXIS || base_type == JS_EVENT_BUTTON)
      {
        item.is_axis = (base_type == JS_EVENT_AXIS);
        item.number = ev.number;
        item.value = ev.value;
        out_packet.js_events.push_back(item);
      }
      continue;
    }

    if (bytes < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
    {
      break;
    }

    if (bytes == 0 || errno == ENODEV || errno == EIO || errno == EBADF || errno == ENXIO)
    {
      last_error_ = (bytes == 0)
          ? "Device EOF (disconnected)"
          : ("Device read disconnect: " + std::string(std::strerror(errno)));
      close();
      return ReadResult::DISCONNECTED;
    }

    last_error_ = "Read error on " + device_path_ + ": " + std::strerror(errno);
    return ReadResult::ERROR;
  }

  if (out_packet.js_events.empty())
  {
    return ReadResult::NO_DATA;
  }

  return ReadResult::OK;
}

std::string LinuxJoyHardware::getDeviceInfo() const
{
  return device_name_ + " (" + device_path_ + ", axes=" +
         std::to_string(num_axes_) + ", buttons=" + std::to_string(num_buttons_) + ")";
}

std::string LinuxJoyHardware::getLastError() const
{
  return last_error_;
}

uint8_t LinuxJoyHardware::getNumAxes() const
{
  return num_axes_;
}

uint8_t LinuxJoyHardware::getNumButtons() const
{
  return num_buttons_;
}

// -----------------------------------------------------------------------------
// SerialPS2Hardware
// -----------------------------------------------------------------------------

namespace
{

speed_t toBaudConstant(int baudrate)
{
  switch (baudrate)
  {
    case 9600:   return B9600;
    case 19200:  return B19200;
    case 38400:  return B38400;
    case 57600:  return B57600;
    case 115200: return B115200;
    default:     return B115200;
  }
}

}  // namespace

SerialPS2Hardware::SerialPS2Hardware(const std::string& device_path, int baudrate)
  : device_path_(device_path),
    baudrate_(baudrate),
    fd_(-1)
{
}

SerialPS2Hardware::~SerialPS2Hardware()
{
  close();
}

bool SerialPS2Hardware::open()
{
  close();

  fd_ = ::open(device_path_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0)
  {
    last_error_ = "Failed to open serial " + device_path_ + ": " + std::strerror(errno);
    return false;
  }

  struct termios tty;
  std::memset(&tty, 0, sizeof(tty));
  if (::tcgetattr(fd_, &tty) != 0)
  {
    last_error_ = "tcgetattr failed on " + device_path_ + ": " + std::strerror(errno);
    close();
    return false;
  }

  const speed_t baud = toBaudConstant(baudrate_);
  ::cfsetispeed(&tty, baud);
  ::cfsetospeed(&tty, baud);

  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~(PARENB | PARODD | CSTOPB | CRTSCTS);
  tty.c_iflag &= ~(IXON | IXOFF | IXANY | IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
  tty.c_lflag = 0;
  tty.c_oflag = 0;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;

  if (::tcsetattr(fd_, TCSANOW, &tty) != 0)
  {
    last_error_ = "tcsetattr failed on " + device_path_ + ": " + std::strerror(errno);
    close();
    return false;
  }

  ::tcflush(fd_, TCIFLUSH);
  rx_buffer_.clear();
  last_error_.clear();
  return true;
}

void SerialPS2Hardware::close()
{
  if (fd_ >= 0)
  {
    ::close(fd_);
    fd_ = -1;
  }
  rx_buffer_.clear();
}

bool SerialPS2Hardware::isOpen() const
{
  return fd_ >= 0;
}

bool SerialPS2Hardware::checkConnected()
{
  if (fd_ < 0)
  {
    return false;
  }

  struct stat st;
  if (::stat(device_path_.c_str(), &st) != 0)
  {
    last_error_ = "Serial device disappeared: " + device_path_;
    close();
    return false;
  }

  return true;
}

bool SerialPS2Hardware::tryExtractFrame(std::vector<uint8_t>& out_payload)
{
  // Frame format: [0xAA, 0x55, len, payload[0..len-1], xor_checksum]
  while (rx_buffer_.size() >= 4)
  {
    if (rx_buffer_[0] != 0xAA || rx_buffer_[1] != 0x55)
    {
      rx_buffer_.erase(rx_buffer_.begin());
      continue;
    }

    const uint8_t len = rx_buffer_[2];
    if (len < 3 || len > 32)
    {
      // Invalid length; drop sync header and re-sync
      rx_buffer_.erase(rx_buffer_.begin());
      continue;
    }

    const std::size_t total_len = static_cast<std::size_t>(len) + 4;
    if (rx_buffer_.size() < total_len)
    {
      return false;  // Wait for more bytes
    }

    uint8_t checksum = len;
    for (std::size_t i = 0; i < len; ++i)
    {
      checksum ^= rx_buffer_[3 + i];
    }

    if (checksum != rx_buffer_[3 + len])
    {
      // Bad checksum; drop first byte and re-sync
      rx_buffer_.erase(rx_buffer_.begin());
      continue;
    }

    out_payload.assign(rx_buffer_.begin() + 3, rx_buffer_.begin() + 3 + len);
    rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + total_len);
    return true;
  }

  return false;
}

ReadResult SerialPS2Hardware::readPacket(HardwarePacket& out_packet)
{
  if (fd_ < 0)
  {
    last_error_ = "Serial device not open";
    return ReadResult::DISCONNECTED;
  }

  uint8_t buf[128];
  while (true)
  {
    const ssize_t n = ::read(fd_, buf, sizeof(buf));
    if (n > 0)
    {
      rx_buffer_.insert(rx_buffer_.end(), buf, buf + n);
      if (rx_buffer_.size() > 512)
      {
        rx_buffer_.erase(rx_buffer_.begin(), rx_buffer_.begin() + (rx_buffer_.size() - 256));
      }
      continue;
    }

    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
    {
      break;
    }

    if (n == 0 || errno == ENODEV || errno == EIO || errno == EBADF || errno == ENXIO)
    {
      last_error_ = "Serial disconnect: " + std::string(std::strerror(errno));
      close();
      return ReadResult::DISCONNECTED;
    }

    last_error_ = "Serial read error: " + std::string(std::strerror(errno));
    return ReadResult::ERROR;
  }

  std::vector<uint8_t> latest_payload;
  bool got_frame = false;
  while (tryExtractFrame(latest_payload))
  {
    got_frame = true;  // Drain to keep only the freshest frame
  }

  if (!got_frame)
  {
    return ReadResult::NO_DATA;
  }

  out_packet.format = PacketFormat::SERIAL_PS2_FRAME;
  out_packet.js_events.clear();
  out_packet.raw_bytes = latest_payload;
  out_packet.timestamp_us = steadyNowUs();
  return ReadResult::OK;
}

std::string SerialPS2Hardware::getDeviceInfo() const
{
  return "Serial PS2 (" + device_path_ + " @ " + std::to_string(baudrate_) + " baud)";
}

std::string SerialPS2Hardware::getLastError() const
{
  return last_error_;
}

uint8_t SerialPS2Hardware::getNumAxes() const
{
  return 4;
}

uint8_t SerialPS2Hardware::getNumButtons() const
{
  return 16;
}

// -----------------------------------------------------------------------------
// Factory
// -----------------------------------------------------------------------------

std::unique_ptr<IPS2Hardware> createHardware(const HardwareConfig& config)
{
  if (config.backend == "serial")
  {
    return std::unique_ptr<IPS2Hardware>(
        new SerialPS2Hardware(config.device_path, config.baudrate));
  }
  return std::unique_ptr<IPS2Hardware>(new LinuxJoyHardware(config.device_path));
}

}  // namespace ps2_driver
