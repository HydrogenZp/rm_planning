#include "rm_planning/rm_planning_node.h"

#include <memory>

#include "rm_common/decision/command_sender.h"
#include "rm_common/ori_tool.h"
#include "ros/console.h"
#include "ros/time.h"
#include "tf2/exceptions.h"
#include "tf2/transform_storage.h"

namespace rm_planning
{
PlanningNode::PlanningNode(ros::NodeHandle& nh)
  : gimbal_cmd_sender_nh_(nh, "gimbal_cmd_sender"), tf_listener_(tf_buffer_)
{
  gimbal_cmd_sender_ = std::make_unique<rm_common::GimbalCommandSender>(gimbal_cmd_sender_nh_);
  gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::AIM);
  gimbal_cmd_sender_->setZero();
  target_timeout_ = ros::Duration(nh.param("target_timeout", 0.1));
  radar_target_timeout_ = ros::Duration(nh.param("radar_target_timeout", target_timeout_.toSec()));
  min_detection_confidence_ = nh.param("min_detection_confidence", 0.0);

  try
  {
    nh.getParam("yaw", yaw_value_);
    yaw_min_ = static_cast<double>(yaw_value_[0]);
    yaw_max_ = static_cast<double>(yaw_value_[1]);
    yaw_inside_vel_ = static_cast<double>(yaw_value_[2]);
    yaw_outside_vel_ = static_cast<double>(yaw_value_[3]);

    nh.getParam("pitch", pitch_value_);
    pitch_min_ = static_cast<double>(pitch_value_[0]);
    pitch_max_ = static_cast<double>(pitch_value_[1]);
    pitch_inside_vel_ = static_cast<double>(pitch_value_[2]);
    pitch_outside_vel_ = static_cast<double>(pitch_value_[3]);

    nh.getParam("breach_threshold", breach_threshold_);
  }
  catch (XmlRpc::XmlRpcException& e)
  {
    ROS_ERROR("%s", e.getMessage().c_str());
  }

  yaw_direct_ = yaw_inside_vel_;
  pitch_direct_ = pitch_inside_vel_;

  enable_direct_ = nh.param("enable_direct", true);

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

  last_radar_detection_time_ = ros::Time();
}

void PlanningNode::search()
{
  geometry_msgs::TransformStamped yaw2pitch;
  try
  {
    yaw2pitch = tf_buffer_.lookupTransform("pitch", "yaw", ros::Time(0));
  }
  catch (tf2::TransformException& ex)
  {
    ROS_WARN("%s", ex.what());
    return;
  }
  double roll_temp{}, pitch{}, yaw_temp{};
  quatToRPY(yaw2pitch.transform.rotation, roll_temp, pitch, yaw_temp);

  geometry_msgs::TransformStamped base_link2yaw;
  try
  {
    base_link2yaw = tf_buffer_.lookupTransform("yaw", "base_link", ros::Time(0));
  }
  catch (tf2::TransformException& ex)
  {
    ROS_WARN("%s", ex.what());
    return;
  }
  double yaw{}, pitch_temp{};
  quatToRPY(base_link2yaw.transform.rotation, roll_temp, pitch_temp, yaw);

  if (yaw >= yaw_max_)
  {
    yaw_direct_ = -yaw_inside_vel_;
    if (yaw - yaw_max_ >= breach_threshold_)
      yaw_direct_ = -yaw_outside_vel_;
  }
  else if (yaw <= yaw_min_)
  {
    yaw_direct_ = yaw_inside_vel_;
    if (yaw - yaw_min_ <= -breach_threshold_)
      yaw_direct_ = yaw_outside_vel_;
  }

  if (pitch >= pitch_max_)
  {
    pitch_direct_ = -pitch_inside_vel_;
    if (pitch - pitch_max_ >= breach_threshold_)
      pitch_direct_ = -pitch_outside_vel_;
  }
  else if (pitch <= pitch_min_)
  {
    pitch_direct_ = pitch_inside_vel_;
    if (pitch - pitch_min_ <= -breach_threshold_)
      pitch_direct_ = pitch_outside_vel_;
  }

  gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::RATE);
  gimbal_cmd_sender_->setZero();
  gimbal_cmd_sender_->getMsg()->rate_yaw = yaw_direct_;
  gimbal_cmd_sender_->getMsg()->rate_pitch = pitch_direct_;
}

void PlanningNode::stateMachine(const ros::Time& time)
{
  if (isAiming(time, last_valid_detection_time_, target_timeout_))
  {
    current_state_ = AIMING;
  }
  else if (enable_direct_ && hasRadarEstimate(time))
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
