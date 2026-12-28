#include "ps2_driver/ps2_ros_node.h"

#include <algorithm>
#include <vector>

namespace ps2_driver
{

PS2ROSNode::PS2ROSNode(ros::NodeHandle& nh, ros::NodeHandle& pnh)
  : nh_(nh),
    pnh_(pnh),
    publish_rate_hz_(50.0),
    diagnostics_interval_sec_(5.0),
    frame_id_("ps2_joy"),
    prev_logged_state_(ConnectionState::DISCONNECTED),
    joy_pub_count_window_(0),
    diag_window_start_us_(steadyNowUs())
{
  HardwareConfig hw_cfg;
  ParserConfig parser_cfg;
  PS2Calibration calibration;
  ControllerConfig ctrl_cfg;

  loadParameters(hw_cfg, parser_cfg, calibration, ctrl_cfg);

  joy_pub_ = nh_.advertise<sensor_msgs::Joy>("/joy", 10);
  status_pub_ = nh_.advertise<std_msgs::Bool>("/ps2/status", 10, true /* latched */);

  std::unique_ptr<IPS2Hardware> hw = createHardware(hw_cfg);
  controller_.reset(new PS2Controller(std::move(hw), parser_cfg, calibration, ctrl_cfg));
}

PS2ROSNode::~PS2ROSNode()
{
  if (controller_)
  {
    publishStatus(false);
    controller_->shutdown();
  }
}

void PS2ROSNode::loadParameters(HardwareConfig& hw_cfg,
                                ParserConfig& parser_cfg,
                                PS2Calibration& calibration,
                                ControllerConfig& ctrl_cfg)
{
  pnh_.param("publish_rate_hz", publish_rate_hz_, 50.0);
  pnh_.param("diagnostics_interval_sec", diagnostics_interval_sec_, 5.0);
  pnh_.param<std::string>("frame_id", frame_id_, "ps2_joy");

  pnh_.param<std::string>("hardware/backend", hw_cfg.backend, "linux_joy");
  pnh_.param<std::string>("hardware/device_path", hw_cfg.device_path, "/dev/input/js0");
  pnh_.param("hardware/baudrate", hw_cfg.baudrate, 115200);

  pnh_.param("controller/reconnect_interval_sec", ctrl_cfg.reconnect_interval_sec, 1.0);
  pnh_.param("controller/data_timeout_sec", ctrl_cfg.data_timeout_sec, 0.0);

  pnh_.param<std::string>("parser/mode", parser_cfg.mode, "auto");
  pnh_.param("parser/dpad_as_axes", parser_cfg.dpad_as_axes, true);
  pnh_.param("parser/dpad_axis_x", parser_cfg.dpad_axis_x, 4);
  pnh_.param("parser/dpad_axis_y", parser_cfg.dpad_axis_y, 5);
  pnh_.param("parser/dpad_axis_threshold", parser_cfg.dpad_axis_threshold, 16000);

  std::vector<int> axis_map_vec;
  if (pnh_.getParam("parser/axis_map", axis_map_vec) && axis_map_vec.size() == 4)
  {
    for (std::size_t i = 0; i < 4; ++i)
    {
      parser_cfg.axis_map[i] = axis_map_vec[i];
    }
  }

  std::vector<int> button_map_vec;
  if (pnh_.getParam("parser/button_map", button_map_vec) && button_map_vec.size() == 16)
  {
    for (std::size_t i = 0; i < 16; ++i)
    {
      parser_cfg.button_map[i] = button_map_vec[i];
    }
  }

  const char* axis_names[4] = {"left_x", "left_y", "right_x", "right_y"};
  for (std::size_t i = 0; i < 4; ++i)
  {
    AxisCalibrationConfig ax_cfg;
    const std::string prefix = std::string("calibration/") + axis_names[i] + "/";
    pnh_.param(prefix + "min", ax_cfg.min_val, -32767);
    pnh_.param(prefix + "center", ax_cfg.center, 0);
    pnh_.param(prefix + "max", ax_cfg.max_val, 32767);

    double dz = 0.10;
    pnh_.param(prefix + "deadzone", dz, 0.10);
    ax_cfg.deadzone = static_cast<float>(dz);

    pnh_.param(prefix + "invert", ax_cfg.invert, false);
    calibration.setAxisConfig(i, ax_cfg);
  }
}

void PS2ROSNode::spin()
{
  const uint64_t start_us = steadyNowUs();
  diag_window_start_us_ = start_us;

  if (controller_->init(start_us))
  {
    const auto diag = controller_->getDiagnostics();
    ROS_INFO("[ps2_driver] Initialized device: %s", diag.device_info.c_str());
    prev_logged_state_ = ConnectionState::CONNECTED;
  }
  else
  {
    const auto diag = controller_->getDiagnostics();
    ROS_WARN("[ps2_driver] Controller not found on startup (%s). Will retry...",
             diag.last_error.c_str());
    prev_logged_state_ = ConnectionState::DISCONNECTED;
    publishStatus(false);
  }

  ros::Rate rate(std::max(1.0, publish_rate_hz_));
  while (ros::ok())
  {
    const uint64_t now_us = steadyNowUs();
    controller_->update(now_us);

    const auto diag = controller_->getDiagnostics();
    logStateTransitionIfChanged(diag.state, diag);

    const bool active = controller_->hasValidData();
    publishStatus(active);

    if (active)
    {
      publishJoy(ros::Time::now());
      ++joy_pub_count_window_;

      const auto& raw = controller_->getRawData();
      const auto& axes = controller_->getAxes();
      ROS_DEBUG_THROTTLE(
          0.5,
          "[ps2_driver] Raw=(%d,%d,%d,%d) Norm=(%.3f,%.3f,%.3f,%.3f) Mode=%s",
          raw.raw_axes[0], raw.raw_axes[1], raw.raw_axes[2], raw.raw_axes[3],
          axes[0], axes[1], axes[2], axes[3],
          toString(diag.mode).c_str());
    }

    logDiagnosticsIfDue(now_us, diag);

    ros::spinOnce();
    rate.sleep();
  }

  ROS_INFO("[ps2_driver] Shutting down PS2 driver.");
  publishStatus(false);
  controller_->shutdown();
}

void PS2ROSNode::publishJoy(const ros::Time& stamp)
{
  sensor_msgs::Joy msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = frame_id_;
  msg.axes = controller_->getAxes();
  msg.buttons = controller_->getButtons();
  joy_pub_.publish(msg);
}

void PS2ROSNode::publishStatus(bool connected_and_valid)
{
  std_msgs::Bool msg;
  msg.data = connected_and_valid;
  status_pub_.publish(msg);
}

void PS2ROSNode::logStateTransitionIfChanged(ConnectionState curr_state,
                                             const ControllerDiagnostics& diag)
{
  if (curr_state == prev_logged_state_)
  {
    return;
  }

  if (curr_state == ConnectionState::CONNECTED)
  {
    ROS_INFO("[ps2_driver] Controller CONNECTED: %s (reconnects=%lu)",
             diag.device_info.c_str(),
             static_cast<unsigned long>(diag.reconnect_count));
  }
  else if (curr_state == ConnectionState::TIMEOUT)
  {
    ROS_WARN("[ps2_driver] Controller communication TIMEOUT (%s)",
             diag.last_error.c_str());
  }
  else
  {
    ROS_ERROR("[ps2_driver] Controller DISCONNECTED (%s)",
              diag.last_error.c_str());
  }

  prev_logged_state_ = curr_state;
}

void PS2ROSNode::logDiagnosticsIfDue(uint64_t now_us, const ControllerDiagnostics& diag)
{
  const double elapsed_sec = static_cast<double>(now_us - diag_window_start_us_) * 1e-6;
  if (elapsed_sec < diagnostics_interval_sec_)
  {
    return;
  }

  const double actual_hz = static_cast<double>(joy_pub_count_window_) / elapsed_sec;
  const double age_sec = (diag.last_valid_data_us > 0 && now_us >= diag.last_valid_data_us)
      ? static_cast<double>(now_us - diag.last_valid_data_us) * 1e-6
      : -1.0;

  ROS_INFO(
      "[ps2_driver] Diag: state=%s, mode=%s, pub_hz=%.1f (target=%.1f), "
      "errors=%lu, reconnects=%lu, last_data_age=%.2fs",
      toString(diag.state).c_str(),
      toString(diag.mode).c_str(),
      actual_hz,
      publish_rate_hz_,
      static_cast<unsigned long>(diag.comm_error_count),
      static_cast<unsigned long>(diag.reconnect_count),
      age_sec);

  joy_pub_count_window_ = 0;
  diag_window_start_us_ = now_us;
}

}  // namespace ps2_driver
