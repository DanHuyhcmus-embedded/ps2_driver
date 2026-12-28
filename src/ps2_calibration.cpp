#include "ps2_driver/ps2_calibration.h"

#include <algorithm>
#include <cmath>

namespace ps2_driver
{

PS2Calibration::PS2Calibration()
{
  // Default configuration suitable for Linux joystick (-32767..32767)
  for (auto& cfg : configs_)
  {
    cfg = AxisCalibrationConfig();
  }
}

PS2Calibration::PS2Calibration(const std::array<AxisCalibrationConfig, 4>& configs)
  : configs_(configs)
{
}

void PS2Calibration::setAxisConfig(std::size_t axis_idx, const AxisCalibrationConfig& config)
{
  if (axis_idx < configs_.size())
  {
    configs_[axis_idx] = config;
  }
}

const AxisCalibrationConfig& PS2Calibration::getAxisConfig(std::size_t axis_idx) const
{
  if (axis_idx >= configs_.size())
  {
    return configs_[0];
  }
  return configs_[axis_idx];
}

float PS2Calibration::normalizeAxis(std::size_t axis_idx, int32_t raw_value) const
{
  if (axis_idx >= configs_.size())
  {
    return 0.0f;
  }

  const AxisCalibrationConfig& cfg = configs_[axis_idx];
  float normalized = 0.0f;

  if (raw_value >= cfg.center)
  {
    const float span = static_cast<float>(cfg.max_val - cfg.center);
    if (span > 1e-6f)
    {
      normalized = static_cast<float>(raw_value - cfg.center) / span;
    }
  }
  else
  {
    const float span = static_cast<float>(cfg.center - cfg.min_val);
    if (span > 1e-6f)
    {
      normalized = static_cast<float>(raw_value - cfg.center) / span;
    }
  }

  // Clamp strictly to [-1.0, 1.0]
  normalized = std::max(-1.0f, std::min(1.0f, normalized));

  // Optional axis inversion
  if (cfg.invert)
  {
    normalized = -normalized;
  }

  // Apply deadzone with smooth rescaling so output starts at 0 outside deadzone
  const float dz = std::max(0.0f, std::min(0.95f, cfg.deadzone));
  const float abs_val = std::fabs(normalized);
  if (abs_val <= dz)
  {
    return 0.0f;
  }

  const float sign = (normalized >= 0.0f) ? 1.0f : -1.0f;
  const float rescaled = (abs_val - dz) / (1.0f - dz);
  return sign * std::max(0.0f, std::min(1.0f, rescaled));
}

void PS2Calibration::normalizeAll(const std::vector<int32_t>& raw_axes,
                                  std::vector<float>& out_axes) const
{
  out_axes.resize(configs_.size(), 0.0f);
  for (std::size_t i = 0; i < configs_.size(); ++i)
  {
    const int32_t raw = (i < raw_axes.size()) ? raw_axes[i] : configs_[i].center;
    out_axes[i] = normalizeAxis(i, raw);
  }
}

void PS2Calibration::calibrateCenter(std::size_t axis_idx, int32_t raw_value)
{
  if (axis_idx < configs_.size())
  {
    configs_[axis_idx].center = raw_value;
  }
}

void PS2Calibration::updateMinMax(std::size_t axis_idx, int32_t raw_value)
{
  if (axis_idx < configs_.size())
  {
    if (raw_value < configs_[axis_idx].min_val)
    {
      configs_[axis_idx].min_val = raw_value;
    }
    if (raw_value > configs_[axis_idx].max_val)
    {
      configs_[axis_idx].max_val = raw_value;
    }
  }
}

}  // namespace ps2_driver
