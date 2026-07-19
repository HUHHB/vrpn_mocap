// MIT License
//
// Copyright (c) 2022 Alvin Sun
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#include "vrpn_mocap/tracker.hpp"

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <regex>
#include <stdexcept>
#include <string>

namespace vrpn_mocap
{

using geometry_msgs::msg::AccelStamped;
using geometry_msgs::msg::PoseStamped;
using geometry_msgs::msg::TwistStamped;
using namespace std::chrono_literals;

namespace
{

size_t ValidatedMaxSensorIndex(const int64_t sensor_index)
{
  constexpr int64_t absolute_max_sensor_index = 4096;
  if (sensor_index < 0 || sensor_index > absolute_max_sensor_index) {
    throw std::invalid_argument("max_sensor_index must be between 0 and 4096");
  }
  return static_cast<size_t>(sensor_index);
}

}  // namespace

std::atomic<uint64_t> Tracker::constructed_count_{0};
std::atomic<uint64_t> Tracker::destroyed_count_{0};
std::atomic<uint64_t> Tracker::live_count_{0};
std::atomic<uint64_t> Tracker::callback_registration_count_{0};
std::atomic<uint64_t> Tracker::callback_unregistration_count_{0};
std::atomic<uint64_t> Tracker::publisher_creation_count_global_{0};

std::string Tracker::ValidNodeName(const std::string & tracker_name)
{
  // replace non alphanum characters with _
  const std::string alnum_name = std::regex_replace(tracker_name, std::regex("[^a-zA-Z0-9_]"), "_");
  // strip consecutive underscores
  const std::string node_name = std::regex_replace(alnum_name, std::regex("_+"), "_");

  return node_name;
}

Tracker::Tracker(const std::string & tracker_name)
: Node(ValidNodeName(tracker_name)),
  name_(tracker_name),
  multi_sensor_(declare_parameter("multi_sensor", false)),
  frame_id_(declare_parameter("frame_id", "world")),
  sensor_data_qos_(declare_parameter("sensor_data_qos", true)),
  use_vrpn_timestamps_(declare_parameter("use_vrpn_timestamps", false)),
  publish_pose_(declare_parameter("publish_pose", true)),
  publish_twist_(declare_parameter("publish_twist", true)),
  publish_accel_(declare_parameter("publish_accel", true)),
  diagnostic_logging_(declare_parameter("diagnostic_logging", false)),
  max_sensor_index_(ValidatedMaxSensorIndex(
      declare_parameter<int64_t>("max_sensor_index", 64))),
  connection_(nullptr),
  vrpn_tracker_(
    name_.c_str(), nullptr, max_sensor_index_, publish_pose_, publish_twist_, publish_accel_)
{
  Init();

  // start main loop when instantiated as a standalone node
  const double update_freq = this->declare_parameter("update_freq", 100.);
  timer_ = this->create_wall_timer(1s / update_freq, std::bind(&Tracker::MainLoop, this));
}

Tracker::Tracker(
  const rclcpp::Node & base_node, const std::string & tracker_name,
  const std::shared_ptr<vrpn_Connection> & connection)
: Node(base_node, ValidNodeName(tracker_name)),
  name_(tracker_name),
  multi_sensor_(base_node.get_parameter("multi_sensor").as_bool()),
  frame_id_(base_node.get_parameter("frame_id").as_string()),
  sensor_data_qos_(base_node.get_parameter("sensor_data_qos").as_bool()),
  use_vrpn_timestamps_(base_node.get_parameter("use_vrpn_timestamps").as_bool()),
  publish_pose_(base_node.get_parameter("publish_pose").as_bool()),
  publish_twist_(base_node.get_parameter("publish_twist").as_bool()),
  publish_accel_(base_node.get_parameter("publish_accel").as_bool()),
  diagnostic_logging_(base_node.get_parameter("diagnostic_logging").as_bool()),
  max_sensor_index_(ValidatedMaxSensorIndex(
      base_node.get_parameter("max_sensor_index").as_int())),
  connection_(connection),
  vrpn_tracker_(
    name_.c_str(), connection.get(), max_sensor_index_, publish_pose_, publish_twist_,
    publish_accel_)
{
  Init();
}

Tracker::~Tracker()
{
  size_t callbacks_unregistered = 0;
  if (callback_registrations_) {
    callbacks_unregistered = callback_registrations_->Reset();
  }

  ++destroyed_count_;
  --live_count_;

  RCLCPP_INFO_STREAM(this->get_logger(), "Destroyed new tracker " << name_);
  if (diagnostic_logging_) {
    RCLCPP_INFO_STREAM(
      this->get_logger(), "diagnostic tracker_destroyed tracker=" << name_ <<
        " tracker_ptr=" << static_cast<void *>(this) << " remote_ptr=" <<
        static_cast<void *>(&vrpn_tracker_) << " callbacks_unregistered=" <<
        callbacks_unregistered <<
        " live=" << live_count_.load() << " destroyed=" << destroyed_count_.load());
  }
}

void Tracker::Init()
{
  callback_registrations_.reset(new CallbackRegistrations());

  const auto register_handler = [this](
    const bool enabled, const std::string & message_type,
    const CallbackRegistrations::Operation & register_operation,
    const CallbackRegistrations::Operation & unregister_operation)
    {
      if (!enabled) {
        return;
      }
      const bool registered = callback_registrations_->Register(
        message_type, register_operation,
        [this, message_type, unregister_operation]() {
          const int result = unregister_operation();
          if (result == 0) {
            ++Tracker::callback_unregistration_count_;
          } else {
            RCLCPP_ERROR(
              this->get_logger(), "Failed to unregister %s callback for tracker %s",
              message_type.c_str(), name_.c_str());
          }
          return result;
        });
      if (!registered) {
        RCLCPP_ERROR(
          this->get_logger(), "Failed to register %s callback for tracker %s",
          message_type.c_str(), name_.c_str());
        throw std::runtime_error(
                "failed to register " + message_type + " callback for tracker " + name_);
      }
      ++callback_registration_count_;
    };

  register_handler(
    publish_pose_, "pose",
    [this]() {return vrpn_tracker_.register_change_handler(this, &Tracker::HandlePose);},
    [this]() {return vrpn_tracker_.unregister_change_handler(this, &Tracker::HandlePose);});
  register_handler(
    publish_twist_, "twist",
    [this]() {return vrpn_tracker_.register_change_handler(this, &Tracker::HandleTwist);},
    [this]() {return vrpn_tracker_.unregister_change_handler(this, &Tracker::HandleTwist);});
  register_handler(
    publish_accel_, "accel",
    [this]() {return vrpn_tracker_.register_change_handler(this, &Tracker::HandleAccel);},
    [this]() {return vrpn_tracker_.unregister_change_handler(this, &Tracker::HandleAccel);});

  ++constructed_count_;
  ++live_count_;
  vrpn_tracker_.shutup = true;

  RCLCPP_INFO_STREAM(this->get_logger(), "Created new tracker " << name_);
  if (diagnostic_logging_) {
    RCLCPP_INFO_STREAM(
      this->get_logger(), "diagnostic tracker_constructed tracker=" << name_ <<
        " tracker_ptr=" << static_cast<void *>(this) << " remote_ptr=" <<
        static_cast<void *>(&vrpn_tracker_) << " callback_registrations=" <<
        callback_registrations_->size() << " live=" << live_count_.load() <<
        " constructed=" << constructed_count_.load());
  }
}

TrackerLifecycleStats Tracker::GetLifecycleStats()
{
  TrackerLifecycleStats stats;
  stats.constructed = constructed_count_.load();
  stats.destroyed = destroyed_count_.load();
  stats.live = live_count_.load();
  stats.callbacks_registered = callback_registration_count_.load();
  stats.callbacks_unregistered = callback_unregistration_count_.load();
  stats.publishers_created = publisher_creation_count_global_.load();
  return stats;
}

void Tracker::MainLoop()
{
  if (ReportRemoteFault()) {
    return;
  }
  vrpn_tracker_.mainloop();
  ReportRemoteFault();
}

bool Tracker::ReportRemoteFault()
{
  if (!vrpn_tracker_.has_fault()) {
    return false;
  }
  if (!remote_fault_reported_) {
    const BoundedTrackerRemote::Fault fault = vrpn_tracker_.fault();
    RCLCPP_ERROR_STREAM(
      this->get_logger(), "VRPN sensor preflight fault; requesting normal shutdown: tracker=" <<
        name_ << " reason=" << static_cast<int>(fault.reason) << " sensor=" << fault.sensor <<
        " message_type=" << fault.message_type);
    remote_fault_reported_ = true;
    rclcpp::shutdown();
  }
  return true;
}

builtin_interfaces::msg::Time Tracker::GetTimestamp(struct timeval vrpn_timestamp)
{
  if (this->use_vrpn_timestamps_) {
    builtin_interfaces::msg::Time stamp;
    stamp.sec = vrpn_timestamp.tv_sec;
    stamp.nanosec = vrpn_timestamp.tv_usec * 1000;

    return stamp;
  }
  return this->get_clock()->now();
}

void VRPN_CALLBACK Tracker::HandlePose(void * data, const vrpn_TRACKERCB tracker_pose)
{
  Tracker * tracker = static_cast<Tracker *>(data);

  // lazy initialization of publisher
  auto pub = tracker->GetOrCreatePublisher<PoseStamped>(
    tracker_pose.sensor, "pose", "pose", &tracker->pose_pubs_);
  if (!pub) {
    return;
  }

  // populate message
  PoseStamped msg;
  msg.header.frame_id = tracker->frame_id_;
  msg.header.stamp = tracker->GetTimestamp(tracker_pose.msg_time);

  msg.pose.position.x = tracker_pose.pos[0];
  msg.pose.position.y = tracker_pose.pos[1];
  msg.pose.position.z = tracker_pose.pos[2];

  msg.pose.orientation.x = tracker_pose.quat[0];
  msg.pose.orientation.y = tracker_pose.quat[1];
  msg.pose.orientation.z = tracker_pose.quat[2];
  msg.pose.orientation.w = tracker_pose.quat[3];

  pub->publish(msg);
}

void VRPN_CALLBACK Tracker::HandleTwist(void * data, const vrpn_TRACKERVELCB tracker_twist)
{
  Tracker * tracker = static_cast<Tracker *>(data);

  // lazy initialization of publisher
  auto pub = tracker->GetOrCreatePublisher<TwistStamped>(
    tracker_twist.sensor, "twist", "twist", &tracker->twist_pubs_);
  if (!pub) {
    return;
  }

  // populate message
  TwistStamped msg;
  msg.header.frame_id = tracker->frame_id_;
  msg.header.stamp = tracker->GetTimestamp(tracker_twist.msg_time);

  msg.twist.linear.x = tracker_twist.vel[0];
  msg.twist.linear.y = tracker_twist.vel[1];
  msg.twist.linear.z = tracker_twist.vel[2];

  const Eigen::Quaterniond quat(
    tracker_twist.vel_quat[3], tracker_twist.vel_quat[0], tracker_twist.vel_quat[1],
    tracker_twist.vel_quat[2]);
  const Eigen::AngleAxisd axis_ang(quat);
  const Eigen::Vector3d rot_vel = axis_ang.axis() * axis_ang.angle() / tracker_twist.vel_quat_dt;
  msg.twist.angular.x = rot_vel.x();
  msg.twist.angular.y = rot_vel.y();
  msg.twist.angular.z = rot_vel.z();

  pub->publish(msg);
}

void VRPN_CALLBACK Tracker::HandleAccel(void * data, const vrpn_TRACKERACCCB tracker_accel)
{
  Tracker * tracker = static_cast<Tracker *>(data);

  // lazy initialization of publisher
  auto pub = tracker->GetOrCreatePublisher<AccelStamped>(
    tracker_accel.sensor, "accel", "accel", &tracker->accel_pubs_);
  if (!pub) {
    return;
  }

  // populate message
  AccelStamped msg;
  msg.header.frame_id = tracker->frame_id_;
  msg.header.stamp = tracker->GetTimestamp(tracker_accel.msg_time);

  msg.accel.linear.x = tracker_accel.acc[0];
  msg.accel.linear.y = tracker_accel.acc[1];
  msg.accel.linear.z = tracker_accel.acc[2];

  const Eigen::Quaterniond quat(
    tracker_accel.acc_quat[3], tracker_accel.acc_quat[0], tracker_accel.acc_quat[1],
    tracker_accel.acc_quat[2]);
  const Eigen::AngleAxisd axis_ang(quat);
  const Eigen::Vector3d rot_acc = axis_ang.axis() * axis_ang.angle() / tracker_accel.acc_quat_dt;
  msg.accel.angular.x = rot_acc.x();
  msg.accel.angular.y = rot_acc.y();
  msg.accel.angular.z = rot_acc.z();

  pub->publish(msg);
}

}  // namespace vrpn_mocap
