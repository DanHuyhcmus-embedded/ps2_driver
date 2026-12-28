#ifndef PS2_DRIVER_PS2_CONTROLLER_H
#define PS2_DRIVER_PS2_CONTROLLER_H

#include "ps2_driver/ps2_calibration.h"
#include "ps2_driver/ps2_hardware.h"
#include "ps2_driver/ps2_parser.h"
#include "ps2_driver/ps2_types.h"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace ps2_driver
{

/**
 * @brief Configuration for controller state & connection management.
 */
struct ControllerConfig
{
  double reconnect_interval_sec = 1.0;  ///< Interval between reconnect attempts
  double data_timeout_sec       = 0.0;  ///< >0 enables packet timeout (useful for serial)
};

/**
 * @brief Diagnostic snapshot of controller state (FR-08).
 */
struct ControllerDiagnostics
{
  ConnectionState state = ConnectionState::DISCONNECTED;
  ControllerMode mode = ControllerMode::UNKNOWN;
  uint64_t reconnect_count = 0;
  uint64_t comm_error_count = 0;
  uint64_t last_valid_data_us = 0;
  std::string device_info;
  std::string last_error;
};

/**
 * @brief Manages PS2 controller connection lifecycle, button edges, and normalized state.
 */
class PS2Controller
{
public:
  PS2Controller(std::unique_ptr<IPS2Hardware> hardware,
                const ParserConfig& parser_cfg = ParserConfig(),
                const PS2Calibration& calibration = PS2Calibration(),
                const ControllerConfig& ctrl_cfg = ControllerConfig());

  ~PS2Controller();

  /**
   * @brief Attempt initial connection (non-fatal if device is absent).
   */
  bool init(uint64_t now_us = steadyNowUs());

  /**
   * @brief Poll hardware, parse packets, handle timeouts/reconnects, and update state.
   */
  void update(uint64_t now_us = steadyNowUs());

  /**
   * @brief Close hardware and reset state cleanly on shutdown.
   */
  void shutdown();

  bool isConnected() const { return state_ == ConnectionState::CONNECTED; }
  bool hasValidData() const { return isConnected() && has_valid_data_; }
  ConnectionState getConnectionState() const { return state_; }
  ControllerMode getMode() const { return raw_data_.mode; }

  const std::vector<float>& getAxes() const { return normalized_axes_; }
  const std::vector<int32_t>& getButtons() const { return buttons_; }
  const RawPS2Data& getRawData() const { return raw_data_; }

  /// Edge detection helpers (FR-03: distinguish held vs just-pressed vs just-released)
  bool isButtonHeld(ButtonIndex btn) const;
  bool isButtonJustPressed(ButtonIndex btn) const;
  bool isButtonJustReleased(ButtonIndex btn) const;

  ControllerDiagnostics getDiagnostics() const;
  PS2Calibration& calibration() { return calibration_; }

private:
  void handleDisconnect(ConnectionState new_state);
  void updateButtonsAndEdges(const std::vector<int32_t>& new_buttons);
  void clearOutputs();

  std::unique_ptr<IPS2Hardware> hardware_;
  PS2Parser parser_;
  PS2Calibration calibration_;
  ControllerConfig config_;

  ConnectionState state_;
  bool has_ever_connected_;
  bool has_valid_data_;

  uint64_t reconnect_count_;
  uint64_t comm_error_count_;
  uint64_t last_valid_data_us_;
  uint64_t last_reconnect_attempt_us_;

  RawPS2Data raw_data_;
  std::vector<float> normalized_axes_;
  std::vector<int32_t> buttons_;
  std::vector<int32_t> prev_buttons_;
  std::vector<bool> just_pressed_;
  std::vector<bool> just_released_;
};

}  // namespace ps2_driver

#endif  // PS2_DRIVER_PS2_CONTROLLER_H
