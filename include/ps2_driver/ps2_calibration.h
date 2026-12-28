#ifndef PS2_DRIVER_PS2_CALIBRATION_H
#define PS2_DRIVER_PS2_CALIBRATION_H

#include "ps2_driver/ps2_types.h"

#include <array>
#include <cstdint>
#include <vector>

namespace ps2_driver
{

/**
 * @brief Per-axis calibration and deadzone parameters.
 */
struct AxisCalibrationConfig
{
  int32_t min_val  = -32767;
  int32_t center   = 0;
  int32_t max_val  = 32767;
  float   deadzone = 0.10f;
  bool    invert   = false;
};

/**
 * @brief Normalizes raw analog joystick values into [-1.0, 1.0] (FR-02).
 */
class PS2Calibration
{
public:
  PS2Calibration();
  explicit PS2Calibration(const std::array<AxisCalibrationConfig, 4>& configs);

  void setAxisConfig(std::size_t axis_idx, const AxisCalibrationConfig& config);
  const AxisCalibrationConfig& getAxisConfig(std::size_t axis_idx) const;

  /**
   * @brief Normalize a single raw axis value into [-1.0, 1.0] with deadzone and inversion.
   */
  float normalizeAxis(std::size_t axis_idx, int32_t raw_value) const;

  /**
   * @brief Normalize all 4 standardized axes.
   */
  void normalizeAll(const std::vector<int32_t>& raw_axes, std::vector<float>& out_axes) const;

  /**
   * @brief Runtime calibration helpers: set center or expand min/max from raw sample.
   */
  void calibrateCenter(std::size_t axis_idx, int32_t raw_value);
  void updateMinMax(std::size_t axis_idx, int32_t raw_value);

private:
  std::array<AxisCalibrationConfig, 4> configs_;
};

}  // namespace ps2_driver

#endif  // PS2_DRIVER_PS2_CALIBRATION_H
