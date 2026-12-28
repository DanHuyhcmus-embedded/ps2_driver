#ifndef PS2_DRIVER_PS2_TYPES_H
#define PS2_DRIVER_PS2_TYPES_H

#include <cstdint>
#include <string>
#include <vector>

namespace ps2_driver
{

/**
 * @brief Standardized axis indices for sensor_msgs/Joy::axes.
 */
enum class AxisIndex : std::size_t
{
  LEFT_X  = 0,
  LEFT_Y  = 1,
  RIGHT_X = 2,
  RIGHT_Y = 3,
  COUNT   = 4
};

/**
 * @brief Standardized button indices for sensor_msgs/Joy::buttons.
 */
enum class ButtonIndex : std::size_t
{
  CROSS    = 0,
  CIRCLE   = 1,
  SQUARE   = 2,
  TRIANGLE = 3,
  L1       = 4,
  R1       = 5,
  L2       = 6,
  R2       = 7,
  SELECT   = 8,
  START    = 9,
  L3       = 10,
  R3       = 11,
  UP       = 12,
  DOWN     = 13,
  LEFT     = 14,
  RIGHT    = 15,
  COUNT    = 16
};

/**
 * @brief Controller operating mode reported by hardware/parser.
 */
enum class ControllerMode
{
  UNKNOWN = 0,
  DIGITAL = 1,
  ANALOG  = 2
};

/**
 * @brief Connection state of the PS2 controller.
 */
enum class ConnectionState
{
  DISCONNECTED = 0,
  CONNECTED    = 1,
  TIMEOUT      = 2
};

/**
 * @brief Result of a non-blocking hardware read attempt.
 */
enum class ReadResult
{
  OK = 0,
  NO_DATA,
  TIMEOUT,
  DISCONNECTED,
  ERROR
};

/**
 * @brief Packet type produced by IPS2Hardware.
 */
enum class PacketFormat
{
  LINUX_JS_EVENTS = 0,  ///< Linux joystick API events (axes/buttons arrays updated incrementally)
  SERIAL_PS2_FRAME      ///< Raw PS2 serial/SPI byte frame
};

/**
 * @brief Single event from Linux joystick interface.
 */
struct JsEventData
{
  bool is_axis;
  bool is_init;
  uint8_t number;
  int16_t value;
};

/**
 * @brief Raw hardware packet passed from PS2Hardware to PS2Parser.
 */
struct HardwarePacket
{
  PacketFormat format = PacketFormat::LINUX_JS_EVENTS;
  std::vector<JsEventData> js_events;  ///< Populated for LINUX_JS_EVENTS
  std::vector<uint8_t> raw_bytes;      ///< Populated for SERIAL_PS2_FRAME
  uint64_t timestamp_us = 0;           ///< Monotonic timestamp in microseconds
};

/**
 * @brief Parsed, uncalibrated controller data in standardized slot order.
 */
struct RawPS2Data
{
  std::vector<int32_t> raw_axes;     ///< Raw values for [LX, LY, RX, RY]
  std::vector<int32_t> raw_buttons;  ///< Raw 0/1 states for 16 standardized buttons
  ControllerMode mode = ControllerMode::UNKNOWN;
  bool valid = false;
  uint64_t timestamp_us = 0;

  RawPS2Data()
    : raw_axes(static_cast<std::size_t>(AxisIndex::COUNT), 0),
      raw_buttons(static_cast<std::size_t>(ButtonIndex::COUNT), 0)
  {}
};

inline std::string toString(ControllerMode mode)
{
  switch (mode)
  {
    case ControllerMode::ANALOG:  return "ANALOG";
    case ControllerMode::DIGITAL: return "DIGITAL";
    default:                      return "UNKNOWN";
  }
}

inline std::string toString(ConnectionState state)
{
  switch (state)
  {
    case ConnectionState::CONNECTED:    return "CONNECTED";
    case ConnectionState::TIMEOUT:      return "TIMEOUT";
    case ConnectionState::DISCONNECTED: return "DISCONNECTED";
    default:                            return "UNKNOWN";
  }
}

}  // namespace ps2_driver

#endif  // PS2_DRIVER_PS2_TYPES_H
