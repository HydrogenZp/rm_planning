#pragma once

#include <memory>
#include <string>

#include <geometry_msgs/PointStamped.h>
#include <ros/ros.h>
#include <std_msgs/Int8.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <rm_common/decision/command_sender.h>
#include <rm_common/ori_tool.h>
#include <rm_radar_msgs/DroneDetection.h>
#include <rm_radar_msgs/DroneTrackData.h>

namespace rm_planning
{
class PlanningNode
{
public:
  explicit PlanningNode(ros::NodeHandle& nh);
  void run();

private:
  void detectionCallback(const rm_radar_msgs::DroneDetection::ConstPtr& msg);
  void lidarDetectionCallback(const rm_radar_msgs::DroneTrackData::ConstPtr& msg);
  void modeCallback(const std_msgs::Int8::ConstPtr& msg);
  bool isAiming(const ros::Time& time, const ros::Time& last_valid_detection_time,
                const ros::Duration& target_timeout) const;
  bool hasRadarEstimate(const ros::Time& time) const;
  void stateMachine(const ros::Time& time);
  void aim();
  void direct(const ros::Time& time);
  void search();

  enum State
  {
    AIMING,
    DIRECT,
    SEARCHING
  };
  State current_state_ = SEARCHING;
  int mode_override_{ 0 };

  ros::Subscriber detection_sub_;
  ros::Subscriber lidar_detection_sub_;
  ros::Subscriber mode_sub_;
  ros::NodeHandle gimbal_cmd_sender_nh_;
  std::unique_ptr<rm_common::GimbalCommandSender> gimbal_cmd_sender_;

  ros::Duration target_timeout_{ 0.1 };
  ros::Duration radar_target_timeout_{ 0.1 };
  double min_detection_confidence_{ 0.0 };
  ros::Time last_valid_detection_time_{};
  ros::Time last_radar_detection_time_{};
  double error_x_{};
  double error_y_{};

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  geometry_msgs::Point radar_approximate_position_{};
  std::string radar_frame_id_{};

  XmlRpc::XmlRpcValue yaw_value_{};
  XmlRpc::XmlRpcValue pitch_value_{};
  double yaw_min_{}, yaw_max_{}, yaw_inside_vel_{}, yaw_outside_vel_{};
  double pitch_min_{}, pitch_max_{}, pitch_inside_vel_{}, pitch_outside_vel_{};
  double yaw_direct_{}, pitch_direct_{};
  double breach_threshold_{ 0.1 };
  double last_yaw_{ 0. };
  double last_pitch_{ 0. };
  ros::Time last_yaw_stamp_{ 0 };
  ros::Time last_pitch_stamp_{ 0 };
  ros::Time search_start_time_{ 0 };
  ros::Duration stuck_timeout_{ 0.3 };
  ros::Duration search_direct_interval_{ 1.0 };
};
}  // namespace rm_planning
