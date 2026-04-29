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

  detection_sub_ = nh.subscribe("/right_camera_Processor/processor/single_result_msg", 1,
                                &PlanningNode::detectionCallback, this);
  lidar_detection_sub_ =
      nh.subscribe("/lidar_detector/lidar_detection", 1, &PlanningNode::lidarDetectionCallback, this);
  mode_sub_ = nh.subscribe("mode_override", 1, &PlanningNode::modeCallback, this);
}

void PlanningNode::run()
{
  stateMachine(ros::Time::now());
}

void PlanningNode::lidarDetectionCallback(const rm_radar_msgs::DroneTrackData::ConstPtr& msg)
{
  radar_approximate_position_ = msg->position;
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

void PlanningNode::modeCallback(const std_msgs::Int8::ConstPtr& msg)
{
  mode_override_ = msg->data;
  ROS_INFO_THROTTLE(1.0, "Mode override: %d (0=auto, 1=aim, 2=search)", mode_override_);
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
}

void PlanningNode::search()
{
  ros::Time now = ros::Time::now();

  if (!search_start_time_.isZero() && (now - search_start_time_) >= search_direct_interval_)
  {
    search_start_time_ = now;
    if (hasRadarEstimate(now))
    {
      geometry_msgs::PointStamped pt;
      pt.header.stamp = last_radar_detection_time_.isZero() ? now : last_radar_detection_time_;
      pt.header.frame_id = radar_frame_id_;
      pt.point = radar_approximate_position_;

      gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::DIRECT);
      gimbal_cmd_sender_->setPoint(pt);
      return;
    }
  }

  gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::RATE);
  gimbal_cmd_sender_->setZero();

  geometry_msgs::TransformStamped yaw2pitch;
  try
  {
    yaw2pitch = tf_buffer_.lookupTransform("yaw", "pitch", ros::Time(0));
  }
  catch (tf2::TransformException& ex)
  {
    ROS_WARN_THROTTLE(1.0, "%s", ex.what());
    return;
  }
  double roll_temp{}, pitch{}, yaw_temp{};
  quatToRPY(yaw2pitch.transform.rotation, roll_temp, pitch, yaw_temp);

  geometry_msgs::TransformStamped base_link2yaw;
  try
  {
    base_link2yaw = tf_buffer_.lookupTransform("base_link", "yaw", ros::Time(0));
  }
  catch (tf2::TransformException& ex)
  {
    ROS_WARN_THROTTLE(1.0, "%s", ex.what());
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

  if (std::abs(yaw - last_yaw_) < 0.001)
  {
    if (!last_yaw_stamp_.isZero() && (ros::Time::now() - last_yaw_stamp_) > stuck_timeout_)
    {
      yaw_direct_ = -yaw_direct_;
      last_yaw_stamp_ = ros::Time::now();
      ROS_WARN_THROTTLE(1.0, "Yaw stuck at %.3f, reversing.", yaw);
    }
  }
  else
  {
    last_yaw_ = yaw;
    last_yaw_stamp_ = ros::Time::now();
  }

  if (std::abs(pitch - last_pitch_) < 0.001)
  {
    if (!last_pitch_stamp_.isZero() && (ros::Time::now() - last_pitch_stamp_) > stuck_timeout_)
    {
      pitch_direct_ = -pitch_direct_;
      last_pitch_stamp_ = ros::Time::now();
      ROS_WARN_THROTTLE(1.0, "Pitch stuck at %.3f, reversing.", pitch);
    }
  }
  else
  {
    last_pitch_ = pitch;
    last_pitch_stamp_ = ros::Time::now();
  }

  gimbal_cmd_sender_->getMsg()->rate_yaw = yaw_direct_;
  gimbal_cmd_sender_->getMsg()->rate_pitch = pitch_direct_;
}

void PlanningNode::stateMachine(const ros::Time& time)
{
  State prev = current_state_;

  if (mode_override_ == 1)
  {
    current_state_ = AIMING;
  }
  else if (mode_override_ == 2)
  {
    current_state_ = SEARCHING;
  }
  else if (isAiming(time, last_valid_detection_time_, target_timeout_))
  {
    current_state_ = AIMING;
  }
  else
  {
    current_state_ = SEARCHING;
  }

  if (current_state_ == SEARCHING && prev != SEARCHING)
    search_start_time_ = ros::Time::now();

  switch (current_state_)
  {
    case AIMING:
      aim();
      break;
    case SEARCHING:
      search();
      break;
    default:
      break;
  }

  gimbal_cmd_sender_->sendCommand(time);
}
}  // namespace rm_planning
