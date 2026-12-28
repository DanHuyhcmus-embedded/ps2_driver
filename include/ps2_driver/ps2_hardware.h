#ifndef PS2_DRIVER_PS2_HARDWARE_H
#define PS2_DRIVER_PS2_HARDWARE_H

#include "ps2_driver/ps2_types.h"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace ps2_driver
{

/**
 * @brief Configuration for hardware transport layer.
 */
struct HardwareConfig
{
  std::string backend = "linux_joy";       ///< "linux_joy" or "serial"
  std::string device_path = "/dev/input/js0";
  int baudrate = 115200;                   ///< Used when backend == "serial"
  int serial_timeout_ms = 50;              ///< Read timeout for serial framing
};

/**
 * @brief Abstract hardware interface for PS2 controller transports (NFR-08).
 */
class IPS2Hardware
{
public:
  virtual ~IPS2Hardware() = default;

  virtual bool open() = 0;
  virtual void close() = 0;
  virtual bool isOpen() const = 0;

  /**
   * @brief Non-blocking read of pending hardware events/frames.
   */
  virtual ReadResult readPacket(HardwarePacket& out_packet) = 0;

  /**
   * @brief Periodic liveness check (e.g., verify device node still exists).
   */
  virtual bool checkConnected() = 0;

  virtual std::string getDeviceInfo() const = 0;
  virtual std::string getLastError() const = 0;
  virtual uint8_t getNumAxes() const = 0;
  virtual uint8_t getNumButtons() const = 0;
};

/**
 * @brief Linux Joystick (/dev/input/jsX) backend for USB PS2 adapters / wireless receivers.
 */
class LinuxJoyHardware : public IPS2Hardware
{
public:
  explicit LinuxJoyHardware(const std::string& device_path);
  ~LinuxJoyHardware() override;

  bool open() override;
  void close() override;
  bool isOpen() const override;

  ReadResult readPacket(HardwarePacket& out_packet) override;
  bool checkConnected() override;

  std::string getDeviceInfo() const override;
  std::string getLastError() const override;
  uint8_t getNumAxes() const override;
  uint8_t getNumButtons() const override;

private:
  std::string device_path_;
  int fd_;
  uint8_t num_axes_;
  uint8_t num_buttons_;
  std::string device_name_;
  std::string last_error_;
};

/**
 * @brief UART/Serial backend for MCU-bridged PS2 controllers.
 *
 * Expects framed packets:
 *   [0xAA, 0x55, payload_len, payload_bytes..., xor_checksum]
 * where payload_bytes is a standard 6-byte or 9-byte Sony PS2 data payload:
 *   [mode_id, btn_low, btn_high, rx, ry, lx, ly] (7 bytes)
 *   or [0xFF, mode_id, 0x5A, btn_low, btn_high, rx, ry, lx, ly] (9 bytes).
 */
class SerialPS2Hardware : public IPS2Hardware
{
public:
  SerialPS2Hardware(const std::string& device_path, int baudrate);
  ~SerialPS2Hardware() override;

  bool open() override;
  void close() override;
  bool isOpen() const override;

  ReadResult readPacket(HardwarePacket& out_packet) override;
  bool checkConnected() override;

  std::string getDeviceInfo() const override;
  std::string getLastError() const override;
  uint8_t getNumAxes() const override;
  uint8_t getNumButtons() const override;

private:
  bool tryExtractFrame(std::vector<uint8_t>& out_payload);

  std::string device_path_;
  int baudrate_;
  int fd_;
  std::string last_error_;
  std::vector<uint8_t> rx_buffer_;
};

/**
 * @brief Factory to instantiate the configured hardware backend.
 */
std::unique_ptr<IPS2Hardware> createHardware(const HardwareConfig& config);

/**
 * @brief Returns monotonic steady-clock timestamp in microseconds.
 */
uint64_t steadyNowUs();

}  // namespace ps2_driver

#endif  // PS2_DRIVER_PS2_HARDWARE_H
