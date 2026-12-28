#include "ps2_driver/ps2_controller.h"

#include <algorithm>

namespace ps2_driver
{

PS2Controller::PS2Controller(std::unique_ptr<IPS2Hardware> hardware,
                             const ParserConfig& parser_cfg,
                             const PS2Calibration& calibration,
                             const ControllerConfig& ctrl_cfg)
  : hardware_(std::move(hardware)),
    parser_(parser_cfg),
    calibration_(calibration),
    config_(ctrl_cfg),
    state_(ConnectionState::DISCONNECTED),
    has_ever_connected_(false),
    has_valid_data_(false),
    reconnect_count_(0),
    comm_error_count_(0),
    last_valid_data_us_(0),
    last_reconnect_attempt_us_(0),
    normalized_axes_(static_cast<std::size_t>(AxisIndex::COUNT), 0.0f),
    buttons_(static_cast<std::size_t>(ButtonIndex::COUNT), 0),
    prev_buttons_(static_cast<std::size_t>(ButtonIndex::COUNT), 0),
    just_pressed_(static_cast<std::size_t>(ButtonIndex::COUNT), false),
    just_released_(static_cast<std::size_t>(ButtonIndex::COUNT), false)
{
}

PS2Controller::~PS2Controller()
{
  shutdown();
}

bool PS2Controller::init(uint64_t now_us)
{
  last_reconnect_attempt_us_ = now_us;
  if (!hardware_)
  {
    state_ = ConnectionState::DISCONNECTED;
    return false;
  }

  if (hardware_->open())
  {
    state_ = ConnectionState::CONNECTED;
    has_ever_connected_ = true;
    has_valid_data_ = false;
    last_valid_data_us_ = now_us;
    parser_.reset();
    return true;
  }

  state_ = ConnectionState::DISCONNECTED;
  has_valid_data_ = false;
  return false;
}

void PS2Controller::shutdown()
{
  if (hardware_)
  {
    hardware_->close();
  }
  handleDisconnect(ConnectionState::DISCONNECTED);
}

void PS2Controller::update(uint64_t now_us)
{
  if (!hardware_)
  {
    return;
  }

  // Handle reconnect when currently disconnected or timed out
  if (!hardware_->isOpen())
  {
    clearOutputs();
    const uint64_t interval_us = static_cast<uint64_t>(
        std::max(0.05, config_.reconnect_interval_sec) * 1e6);

    if (now_us - last_reconnect_attempt_us_ >= interval_us)
    {
      last_reconnect_attempt_us_ = now_us;
      if (hardware_->open())
      {
        if (has_ever_connected_)
        {
          ++reconnect_count_;
        }
        has_ever_connected_ = true;
        has_valid_data_ = false;
        state_ = ConnectionState::CONNECTED;
        last_valid_data_us_ = now_us;
        parser_.reset();
      }
    }
    return;
  }

  // Hardware is open: poll for packets
  HardwarePacket pkt;
  const ReadResult res = hardware_->readPacket(pkt);

  if (res == ReadResult::OK)
  {
    if (parser_.parse(pkt, raw_data_) && raw_data_.valid)
    {
      last_valid_data_us_ = now_us;
      has_valid_data_ = true;
      state_ = ConnectionState::CONNECTED;

      calibration_.normalizeAll(raw_data_.raw_axes, normalized_axes_);
      updateButtonsAndEdges(raw_data_.raw_buttons);
    }
    else
    {
      // Discard invalid packet (FR-06)
      ++comm_error_count_;
    }
    return;
  }

  if (res == ReadResult::NO_DATA)
  {
    if (!hardware_->checkConnected())
    {
      handleDisconnect(ConnectionState::DISCONNECTED);
      return;
    }

    // Optional packet timeout (primarily for continuous serial streams)
    if (config_.data_timeout_sec > 0.0)
    {
      const uint64_t timeout_us = static_cast<uint64_t>(config_.data_timeout_sec * 1e6);
      if (now_us - last_valid_data_us_ > timeout_us)
      {
        ++comm_error_count_;
        handleDisconnect(ConnectionState::TIMEOUT);
      }
    }
    return;
  }

  if (res == ReadResult::DISCONNECTED)
  {
    handleDisconnect(ConnectionState::DISCONNECTED);
    return;
  }

  // ReadResult::TIMEOUT or ReadResult::ERROR
  ++comm_error_count_;
  if (res == ReadResult::TIMEOUT)
  {
    handleDisconnect(ConnectionState::TIMEOUT);
  }
  else
  {
    handleDisconnect(ConnectionState::DISCONNECTED);
  }
}

void PS2Controller::handleDisconnect(ConnectionState new_state)
{
  if (hardware_ && hardware_->isOpen())
  {
    hardware_->close();
  }
  state_ = new_state;
  has_valid_data_ = false;
  parser_.reset();
  clearOutputs();
}

void PS2Controller::clearOutputs()
{
  std::fill(normalized_axes_.begin(), normalized_axes_.end(), 0.0f);
  std::fill(buttons_.begin(), buttons_.end(), 0);
  std::fill(prev_buttons_.begin(), prev_buttons_.end(), 0);
  std::fill(just_pressed_.begin(), just_pressed_.end(), false);
  std::fill(just_released_.begin(), just_released_.end(), false);
  raw_data_ = RawPS2Data();
}

void PS2Controller::updateButtonsAndEdges(const std::vector<int32_t>& new_buttons)
{
  const std::size_t count = buttons_.size();
  for (std::size_t i = 0; i < count; ++i)
  {
    const int32_t curr = (i < new_buttons.size() && new_buttons[i] != 0) ? 1 : 0;
    const int32_t prev = buttons_[i];

    prev_buttons_[i] = prev;
    buttons_[i] = curr;
    just_pressed_[i] = (prev == 0 && curr == 1);
    just_released_[i] = (prev == 1 && curr == 0);
  }
}

bool PS2Controller::isButtonHeld(ButtonIndex btn) const
{
  const std::size_t idx = static_cast<std::size_t>(btn);
  return idx < buttons_.size() && buttons_[idx] != 0;
}

bool PS2Controller::isButtonJustPressed(ButtonIndex btn) const
{
  const std::size_t idx = static_cast<std::size_t>(btn);
  return idx < just_pressed_.size() && just_pressed_[idx];
}

bool PS2Controller::isButtonJustReleased(ButtonIndex btn) const
{
  const std::size_t idx = static_cast<std::size_t>(btn);
  return idx < just_released_.size() && just_released_[idx];
}

ControllerDiagnostics PS2Controller::getDiagnostics() const
{
  ControllerDiagnostics diag;
  diag.state = state_;
  diag.mode = raw_data_.mode;
  diag.reconnect_count = reconnect_count_;
  diag.comm_error_count = comm_error_count_;
  diag.last_valid_data_us = last_valid_data_us_;
  if (hardware_)
  {
    diag.device_info = hardware_->getDeviceInfo();
    diag.last_error = hardware_->getLastError();
  }
  return diag;
}

}  // namespace ps2_driver
