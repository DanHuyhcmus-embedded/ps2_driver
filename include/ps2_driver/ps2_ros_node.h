#ifndef PS2_DRIVER_PS2_ROS_NODE_H
#define PS2_DRIVER_PS2_ROS_NODE_H

#include "ps2_driver/ps2_controller.h"

#include <ros/ros.h>
#include <sensor_msgs/Joy.h>
#include <std_msgs/Bool.h>

#include <cstdint>
#include <memory>
#include <string>

namespace ps2_driver
{

/**
 * @brief ROS1 wrapper node managing parameters, /joy & /ps2/status publishers, and diagnostics.
 */
class PS2ROSNode
{
public:
  PS2ROSNode(ros::NodeHandle& nh, ros::NodeHandle& pnh);
  ~PS2ROSNode();

  /**
   * @brief Initialize hardware connection and start main polling loop.
   */
  void spin();

private:
  void loadParameters(HardwareConfig& hw_cfg,
                      ParserConfig& parser_cfg,
                      PS2Calibration& calibration,
                      ControllerConfig& ctrl_cfg);

  void publishJoy(const ros::Time& stamp);
  void publishStatus(bool connected_and_valid);
  void logStateTransitionIfChanged(ConnectionState curr_state, const ControllerDiagnostics& diag);
  void logDiagnosticsIfDue(uint64_t now_us, const ControllerDiagnostics& diag);

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;

  ros::Publisher joy_pub_;
  ros::Publisher status_pub_;

  std::unique_ptr<PS2Controller> controller_;

  double publish_rate_hz_;
  double diagnostics_interval_sec_;
  std::string frame_id_;

  ConnectionState prev_logged_state_;
  uint64_t joy_pub_count_window_;
  uint64_t diag_window_start_us_;
};

}  // namespace ps2_driver

#endif  // PS2_DRIVER_PS2_ROS_NODE_H
