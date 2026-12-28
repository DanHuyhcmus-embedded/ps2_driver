#include "ps2_driver/ps2_parser.h"

#include <algorithm>
#include <cstdlib>

namespace ps2_driver
{

PS2Parser::PS2Parser(const ParserConfig& config)
  : config_(config),
    hw_axes_(16, 0),
    hw_buttons_(32, 0),
    has_received_analog_axis_(false),
    parse_error_count_(0)
{
}

void PS2Parser::setConfig(const ParserConfig& config)
{
  config_ = config;
}

void PS2Parser::reset()
{
  std::fill(hw_axes_.begin(), hw_axes_.end(), 0);
  std::fill(hw_buttons_.begin(), hw_buttons_.end(), 0);
  has_received_analog_axis_ = false;
}

bool PS2Parser::parse(const HardwarePacket& packet, RawPS2Data& out_data)
{
  if (packet.format == PacketFormat::LINUX_JS_EVENTS)
  {
    return parseLinuxJsEvents(packet, out_data);
  }
  if (packet.format == PacketFormat::SERIAL_PS2_FRAME)
  {
    return parseSerialFrame(packet, out_data);
  }

  ++parse_error_count_;
  out_data.valid = false;
  return false;
}

bool PS2Parser::parseLinuxJsEvents(const HardwarePacket& packet, RawPS2Data& out_data)
{
  if (packet.js_events.empty())
  {
    out_data.valid = false;
    return false;
  }

  for (const auto& ev : packet.js_events)
  {
    if (ev.is_axis)
    {
      if (ev.number >= hw_axes_.size())
      {
        hw_axes_.resize(static_cast<std::size_t>(ev.number) + 1, 0);
      }
      hw_axes_[ev.number] = static_cast<int32_t>(ev.value);

      // Detect analog capability if any stick axis reports intermediate or active analog values
      for (int mapped_ax : config_.axis_map)
      {
        if (mapped_ax == static_cast<int>(ev.number))
        {
          if (std::abs(static_cast<int>(ev.value)) > 0 &&
              std::abs(static_cast<int>(ev.value)) < 32767)
          {
            has_received_analog_axis_ = true;
          }
        }
      }
    }
    else
    {
      if (ev.number >= hw_buttons_.size())
      {
        hw_buttons_.resize(static_cast<std::size_t>(ev.number) + 1, 0);
      }
      hw_buttons_[ev.number] = (ev.value != 0) ? 1 : 0;
    }
  }

  // Map axes to standardized [LX, LY, RX, RY]
  for (std::size_t i = 0; i < static_cast<std::size_t>(AxisIndex::COUNT); ++i)
  {
    const int hw_idx = config_.axis_map[i];
    if (hw_idx >= 0 && static_cast<std::size_t>(hw_idx) < hw_axes_.size())
    {
      out_data.raw_axes[i] = hw_axes_[static_cast<std::size_t>(hw_idx)];
    }
    else
    {
      out_data.raw_axes[i] = 0;
    }
  }

  // Map buttons to standardized 16 slots
  for (std::size_t i = 0; i < static_cast<std::size_t>(ButtonIndex::COUNT); ++i)
  {
    const int hw_idx = config_.button_map[i];
    if (hw_idx >= 0 && static_cast<std::size_t>(hw_idx) < hw_buttons_.size())
    {
      out_data.raw_buttons[i] = hw_buttons_[static_cast<std::size_t>(hw_idx)];
    }
    else
    {
      out_data.raw_buttons[i] = 0;
    }
  }

  // Optional D-Pad from hat axes
  if (config_.dpad_as_axes)
  {
    if (config_.dpad_axis_x >= 0 &&
        static_cast<std::size_t>(config_.dpad_axis_x) < hw_axes_.size())
    {
      const int32_t x_val = hw_axes_[static_cast<std::size_t>(config_.dpad_axis_x)];
      out_data.raw_buttons[static_cast<std::size_t>(ButtonIndex::LEFT)] =
          (x_val <= -config_.dpad_axis_threshold) ? 1 : 0;
      out_data.raw_buttons[static_cast<std::size_t>(ButtonIndex::RIGHT)] =
          (x_val >= config_.dpad_axis_threshold) ? 1 : 0;
    }
    if (config_.dpad_axis_y >= 0 &&
        static_cast<std::size_t>(config_.dpad_axis_y) < hw_axes_.size())
    {
      const int32_t y_val = hw_axes_[static_cast<std::size_t>(config_.dpad_axis_y)];
      out_data.raw_buttons[static_cast<std::size_t>(ButtonIndex::UP)] =
          (y_val <= -config_.dpad_axis_threshold) ? 1 : 0;
      out_data.raw_buttons[static_cast<std::size_t>(ButtonIndex::DOWN)] =
          (y_val >= config_.dpad_axis_threshold) ? 1 : 0;
    }
  }

  out_data.mode = has_received_analog_axis_ ? ControllerMode::ANALOG : ControllerMode::ANALOG;
  applyConfiguredMode(out_data);
  out_data.timestamp_us = packet.timestamp_us;
  out_data.valid = true;
  return true;
}

bool PS2Parser::parseSerialFrame(const HardwarePacket& packet, RawPS2Data& out_data)
{
  const auto& bytes = packet.raw_bytes;
  // Support 7-byte [mode, btn_lo, btn_hi, rx, ry, lx, ly]
  // or 9-byte [0xFF, mode, 0x5A, btn_lo, btn_hi, rx, ry, lx, ly]
  std::size_t offset = 0;
  uint8_t mode_byte = 0;

  if (bytes.size() == 7)
  {
    mode_byte = bytes[0];
    offset = 1;
  }
  else if (bytes.size() == 9)
  {
    if (bytes[2] != 0x5A)
    {
      ++parse_error_count_;
      out_data.valid = false;
      return false;
    }
    mode_byte = bytes[1];
    offset = 3;
  }
  else
  {
    ++parse_error_count_;
    out_data.valid = false;
    return false;
  }

  // Sony PS2 mode IDs: 0x41 = Digital, 0x73 = Analog Red, 0x79 = DualShock2 Analog
  if (mode_byte == 0x73 || mode_byte == 0x79)
  {
    out_data.mode = ControllerMode::ANALOG;
  }
  else if (mode_byte == 0x41)
  {
    out_data.mode = ControllerMode::DIGITAL;
  }
  else
  {
    // 0xFF or unknown mode -> controller not responding / invalid
    ++parse_error_count_;
    out_data.mode = ControllerMode::UNKNOWN;
    out_data.valid = false;
    return false;
  }

  // PS2 buttons are active-low (0 = pressed, 1 = released)
  const uint16_t btn_word = static_cast<uint16_t>(
      bytes[offset] | (static_cast<uint16_t>(bytes[offset + 1]) << 8));
  const uint16_t active_high = static_cast<uint16_t>(~btn_word);

  // Bit order in Sony PS2 protocol:
  // Byte 0: bit0=SELECT, bit1=L3, bit2=R3, bit3=START, bit4=UP, bit5=RIGHT, bit6=DOWN, bit7=LEFT
  // Byte 1: bit8=L2, bit9=R2, bit10=L1, bit11=R1, bit12=TRIANGLE, bit13=CIRCLE, bit14=CROSS, bit15=SQUARE
  const auto bitSet = [active_high](int bit) -> int32_t {
    return ((active_high >> bit) & 0x01) ? 1 : 0;
  };

  out_data.raw_buttons[static_cast<std::size_t>(ButtonIndex::SELECT)]   = bitSet(0);
  out_data.raw_buttons[static_cast<std::size_t>(ButtonIndex::L3)]       = bitSet(1);
  out_data.raw_buttons[static_cast<std::size_t>(ButtonIndex::R3)]       = bitSet(2);
  out_data.raw_buttons[static_cast<std::size_t>(ButtonIndex::START)]    = bitSet(3);
  out_data.raw_buttons[static_cast<std::size_t>(ButtonIndex::UP)]       = bitSet(4);
  out_data.raw_buttons[static_cast<std::size_t>(ButtonIndex::RIGHT)]    = bitSet(5);
  out_data.raw_buttons[static_cast<std::size_t>(ButtonIndex::DOWN)]     = bitSet(6);
  out_data.raw_buttons[static_cast<std::size_t>(ButtonIndex::LEFT)]     = bitSet(7);
  out_data.raw_buttons[static_cast<std::size_t>(ButtonIndex::L2)]       = bitSet(8);
  out_data.raw_buttons[static_cast<std::size_t>(ButtonIndex::R2)]       = bitSet(9);
  out_data.raw_buttons[static_cast<std::size_t>(ButtonIndex::L1)]       = bitSet(10);
  out_data.raw_buttons[static_cast<std::size_t>(ButtonIndex::R1)]       = bitSet(11);
  out_data.raw_buttons[static_cast<std::size_t>(ButtonIndex::TRIANGLE)] = bitSet(12);
  out_data.raw_buttons[static_cast<std::size_t>(ButtonIndex::CIRCLE)]   = bitSet(13);
  out_data.raw_buttons[static_cast<std::size_t>(ButtonIndex::CROSS)]    = bitSet(14);
  out_data.raw_buttons[static_cast<std::size_t>(ButtonIndex::SQUARE)]   = bitSet(15);

  if (out_data.mode == ControllerMode::ANALOG)
  {
    out_data.raw_axes[static_cast<std::size_t>(AxisIndex::RIGHT_X)] = static_cast<int32_t>(bytes[offset + 2]);
    out_data.raw_axes[static_cast<std::size_t>(AxisIndex::RIGHT_Y)] = static_cast<int32_t>(bytes[offset + 3]);
    out_data.raw_axes[static_cast<std::size_t>(AxisIndex::LEFT_X)]  = static_cast<int32_t>(bytes[offset + 4]);
    out_data.raw_axes[static_cast<std::size_t>(AxisIndex::LEFT_Y)]  = static_cast<int32_t>(bytes[offset + 5]);
  }
  else
  {
    std::fill(out_data.raw_axes.begin(), out_data.raw_axes.end(), 128);
  }

  applyConfiguredMode(out_data);
  out_data.timestamp_us = packet.timestamp_us;
  out_data.valid = true;
  return true;
}

void PS2Parser::applyConfiguredMode(RawPS2Data& data) const
{
  if (config_.mode == "digital")
  {
    data.mode = ControllerMode::DIGITAL;
  }
  else if (config_.mode == "analog")
  {
    data.mode = ControllerMode::ANALOG;
  }
}

}  // namespace ps2_driver
