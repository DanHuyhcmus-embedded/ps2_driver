#include "ps2_driver/ps2_ros_node.h"

#include <ros/ros.h>

int main(int argc, char** argv)
{
  ros::init(argc, argv, "ps2_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  ps2_driver::PS2ROSNode node(nh, pnh);
  node.spin();

  return 0;
}
