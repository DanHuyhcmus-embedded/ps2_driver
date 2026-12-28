#ifndef PS2_DRIVER_PS2_PARSER_H
#define PS2_DRIVER_PS2_PARSER_H

#include "ps2_driver/ps2_types.h"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace ps2_driver
{

/**
 * @brief Configurable mapping and parsing options (loaded from YAML, FR-03 & FR-07).
 */
struct ParserConfig
{
  std::string mode = "auto";  ///< "auto", "analog", or "digital"

  /// Hardware axis index for [LX, LY, RX, RY]. -1 means unmapped.
  std::array<int, 4> axis_map = {{0, 1, 2, 3}};

  /// Hardware button index for each of the 16 standardized ButtonIndex slots. -1 means unmapped.
  std::array<int, 16> button_map = {{
    0, 1, 2, 3,     // Cross, Circle, Square, Triangle
    4, 5, 6, 7,     // L1, R1, L2, R2
    8, 9, 10, 11,   // Select, Start, L3, R3
    12, 13, 14, 15  // Up, Down, Left, Right
  }};

  /// Many USB PS2 adapters expose D-Pad as a pair of hat axes (e.g., axes 4 and 5)
  bool dpad_as_axes = true;
  int dpad_axis_x = 4;
  int dpad_axis_y = 5;
  int dpad_axis_threshold = 16000;
};

/**
 * @brief Decodes HardwarePacket into standardized RawPS2Data and validates integrity.
 */
class PS2Parser
{
public:
  explicit PS2Parser(const ParserConfig& config = ParserConfig());

  void setConfig(const ParserConfig& config);
  const ParserConfig& getConfig() const { return config_; }

  /**
   * @brief Reset internal incremental state (must be called on disconnect).
   */
  void reset();

  /**
   * @brief Parse a HardwarePacket and update internal RawPS2Data state.
   * @return true if the packet was valid and state was updated.
   */
  bool parse(const HardwarePacket& packet, RawPS2Data& out_data);

private:
  bool parseLinuxJsEvents(const HardwarePacket& packet, RawPS2Data& out_data);
  bool parseSerialFrame(const HardwarePacket& packet, RawPS2Data& out_data);
  void applyConfiguredMode(RawPS2Data& data) const;

  ParserConfig config_;
  std::vector<int32_t> hw_axes_;
  std::vector<int32_t> hw_buttons_;
  bool has_received_analog_axis_;
  uint64_t parse_error_count_;
};

}  // namespace ps2_driver

#endif  // PS2_DRIVER_PS2_PARSER_H
