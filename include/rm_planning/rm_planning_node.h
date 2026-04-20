#pragma once

#include "ros/subscriber.h"
#include "ros/time.h"
#include <memory>

#include <ros/ros.h>

#include <rm_common/decision/command_sender.h>
#include <rm_radar_msgs/DroneDetection.h>

namespace rm_planning
{
class PlanningNode
{
public:
  explicit PlanningNode(ros::NodeHandle& nh);
  void run();

private:
  void detectionCallback(const rm_radar_msgs::DroneDetection::ConstPtr& msg);
  void lidardetectionCallback (const rm_radar_msgs::DroneDetection::ConstPtr& msg);
  void sendCommand(const ros::Time& time);
  bool isAimming(const ros::Time& time, const ros::Time& last_valid_detection_time,
               const ros::Duration& target_timeout);

  ros::Subscriber detection_sub_;
  ros::Subscriber lidar_detection_sub_;
  ros::NodeHandle gimbal_cmd_sender_nh_;
  std::unique_ptr<rm_common::GimbalCommandSender> gimbal_cmd_sender_;

  ros::Duration target_timeout_{ 0.1 };
  double min_detection_confidence_{ 0.0 };
  ros::Time last_valid_detection_time_{};
  double error_x_{};
  double error_y_{};

  geometry_msgs::Point radar_approximate_position_{};
};
}  // namespace rm_planning
