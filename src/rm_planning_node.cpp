#include "rm_planning/rm_planning_node.h"

#include "rm_common/decision/command_sender.h"
#include "ros/time.h"

#include <memory>

namespace rm_planning
{
PlanningNode::PlanningNode(ros::NodeHandle& nh) : gimbal_cmd_sender_nh_(nh, "gimbal_cmd_sender")
{
  gimbal_cmd_sender_ = std::make_unique<rm_common::GimbalCommandSender>(gimbal_cmd_sender_nh_);
  gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::AIM);
  gimbal_cmd_sender_->setZero();
  target_timeout_ = ros::Duration(nh.param("target_timeout", 0.1));
  radar_target_timeout_ = ros::Duration(nh.param("radar_target_timeout", target_timeout_.toSec()));
  min_detection_confidence_ = nh.param("min_detection_confidence", 0.0);

  detection_sub_ = nh.subscribe("/right_camera_Processor/processor/single_result_msg", 1,
                                &PlanningNode::detectionCallback, this);
  lidar_detection_sub_ =
      nh.subscribe("/lidar_detector/lidar_detection", 1, &PlanningNode::lidarDetectionCallback, this);
}

void PlanningNode::run()
{
  stateMachine(ros::Time::now());
}

void PlanningNode::lidarDetectionCallback(const rm_radar_msgs::DroneDetection::ConstPtr& msg)
{
  radar_approximate_position_ = msg->centroid;
  radar_frame_id_ = msg->header.frame_id;
  last_radar_detection_time_ = msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp;
}

void PlanningNode::detectionCallback(const rm_radar_msgs::DroneDetection::ConstPtr& msg)
{
  if (msg->confidence < min_detection_confidence_)
  {
    return;
  }
  error_x_ = msg->error_x;
  error_y_ = msg->error_y;
  last_valid_detection_time_ = msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp;
}

bool PlanningNode::isAiming(const ros::Time& time, const ros::Time& last_valid_detection_time,
                            const ros::Duration& target_timeout) const
{
  return !last_valid_detection_time.isZero() && (time - last_valid_detection_time <= target_timeout);
}

bool PlanningNode::hasRadarEstimate(const ros::Time& time) const
{
  return !last_radar_detection_time_.isZero() && (time - last_radar_detection_time_ <= radar_target_timeout_);
}

void PlanningNode::aim()
{
  gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::AIM);
  gimbal_cmd_sender_->setAimError(error_x_, error_y_);
}

void PlanningNode::direct(const ros::Time& time)
{
  geometry_msgs::PointStamped radar_target;
  radar_target.header.stamp = last_radar_detection_time_.isZero() ? time : last_radar_detection_time_;
  radar_target.header.frame_id = radar_frame_id_;
  radar_target.point = radar_approximate_position_;

  gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::DIRECT);
  gimbal_cmd_sender_->setPoint(radar_target);

  // Consume the latest radar estimate so the next cycle enters SEARCHING.
  last_radar_detection_time_ = ros::Time();
}

void PlanningNode::search()
{
  // Search behavior will be implemented later.
  gimbal_cmd_sender_->setZero();
}

void PlanningNode::stateMachine(const ros::Time& time)
{
  if (isAiming(time, last_valid_detection_time_, target_timeout_))
  {
    current_state_ = AIMING;
  }
  else if (hasRadarEstimate(time))
  {
    current_state_ = DIRECT;
  }
  else
  {
    current_state_ = SEARCHING;
  }

  switch (current_state_)
  {
    case AIMING:
      aim();
      break;
    case DIRECT:
      direct(time);
      current_state_ = SEARCHING;
      break;
    case SEARCHING:
      search();
      break;
  }

  gimbal_cmd_sender_->sendCommand(time);
}
}  // namespace rm_planning
