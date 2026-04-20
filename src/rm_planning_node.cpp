#include "rm_planning/rm_planning_node.h"
#include "rm_radar_msgs/DroneDetection.h"

namespace rm_planning
{
PlanningNode::PlanningNode(ros::NodeHandle& nh) : gimbal_cmd_sender_nh_(nh, "gimbal_cmd_sender")
{
  gimbal_cmd_sender_ = std::make_unique<rm_common::GimbalCommandSender>(gimbal_cmd_sender_nh_);
  gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::AIM);
  gimbal_cmd_sender_->setZero();
  target_timeout_ = ros::Duration(nh.param("target_timeout", 0.1));
  min_detection_confidence_ = nh.param("min_detection_confidence", 0.0);

  detection_sub_ = nh.subscribe("/right_camera_Processor/processor/single_result_msg", 1,
                                &PlanningNode::detectionCallback, this);
  lidar_detection_sub_ = nh.subscribe("/lidar_detector/lidar_detection", 1, &PlanningNode::lidardetectionCallback, this);
}


void PlanningNode::run()
{
  sendCommand(ros::Time::now());
}

void PlanningNode::lidardetectionCallback(const rm_radar_msgs::DroneDetection::ConstPtr& msg){
  radar_approximate_position_ = msg->centroid;
  return;
}

void PlanningNode::detectionCallback(const rm_radar_msgs::DroneDetection::ConstPtr& msg)
{
  if (msg->confidence < min_detection_confidence_)
    return;
  error_x_ = msg->error_x;
  error_y_ = msg->error_y;
  last_valid_detection_time_ = msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp;
}

void PlanningNode::sendCommand(const ros::Time& time)
{
  gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::AIM);
   is_aiming_ = !last_valid_detection_time_.isZero() && (time - last_valid_detection_time_ <= target_timeout_);
  if (is_aiming_)
    gimbal_cmd_sender_->setAimError(error_x_, error_y_);
  else
    gimbal_cmd_sender_->setAimError(0.0, 0.0);
  gimbal_cmd_sender_->sendCommand(time);
}
}  // namespace rm_planning
