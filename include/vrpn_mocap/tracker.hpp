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

#ifndef VRPN_MOCAP__TRACKER_HPP_
#define VRPN_MOCAP__TRACKER_HPP_

#include <atomic>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "vrpn_Connection.h"
#include "vrpn_Tracker.h"

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/accel_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/rclcpp.hpp"
#include "vrpn_mocap/bounded_tracker_remote.hpp"
#include "vrpn_mocap/lifecycle.hpp"

namespace vrpn_mocap
{

struct TrackerLifecycleStats
{
  uint64_t constructed{0};
  uint64_t destroyed{0};
  uint64_t live{0};
  uint64_t callbacks_registered{0};
  uint64_t callbacks_unregistered{0};
  uint64_t publishers_created{0};
};

/**
 * @brief a ROS2 node for tracking a single object in a VRPN network
 */
class Tracker : public rclcpp::Node
{
public:
  RCLCPP_SMART_PTR_DEFINITIONS(Tracker)

  /**
   * @brief constructor
   *
   * @param tracker_name name of the object to track
   */
  explicit Tracker(const std::string & tracker_name);

  /**
   * @brief destructor
   */
  ~Tracker();

  static TrackerLifecycleStats GetLifecycleStats();

protected:
  /**
   * @brief single object tracker created only from Client
   *
   * @param base_node VRPNClient node
   * @param name tracker name
   * @param connection vrpn connection pointer (looked up from tracker name if nullptr)
   * @see vrpn_mocap::Client
   */
  Tracker(
    const rclcpp::Node & base_node, const std::string & tracker_name,
    const std::shared_ptr<vrpn_Connection> & connection = nullptr);

private:
  template<typename MsgT>
  using PublisherT = rclcpp::Publisher<MsgT>;

  template<typename ... Args>
  static Tracker::SharedPtr private_make_shared(Args && ... args)
  {
    class TrackerDerived : public Tracker
    {
public:
      explicit TrackerDerived(Args && ... args)
      : Tracker(std::forward<Args>(args)...) {}
    };

    return std::make_shared<TrackerDerived>(std::forward<Args>(args)...);
  }

  void Init();

  void MainLoop();

  bool ReportRemoteFault();

  std::string ValidNodeName(const std::string & name);

  const std::string name_;
  const bool multi_sensor_;
  const std::string frame_id_;
  const bool sensor_data_qos_;
  const bool use_vrpn_timestamps_;
  const bool publish_pose_;
  const bool publish_twist_;
  const bool publish_accel_;
  const bool diagnostic_logging_;
  const size_t max_sensor_index_;
  const std::shared_ptr<vrpn_Connection> connection_;

  BoundedTrackerRemote vrpn_tracker_;
  std::unique_ptr<CallbackRegistrations> callback_registrations_;

  std::vector<PublisherT<geometry_msgs::msg::PoseStamped>::SharedPtr> pose_pubs_;
  std::vector<PublisherT<geometry_msgs::msg::TwistStamped>::SharedPtr> twist_pubs_;
  std::vector<PublisherT<geometry_msgs::msg::AccelStamped>::SharedPtr> accel_pubs_;

  rclcpp::TimerBase::SharedPtr timer_;

  uint64_t publisher_creation_count_{0};
  bool remote_fault_reported_{false};

  static std::atomic<uint64_t> constructed_count_;
  static std::atomic<uint64_t> destroyed_count_;
  static std::atomic<uint64_t> live_count_;
  static std::atomic<uint64_t> callback_registration_count_;
  static std::atomic<uint64_t> callback_unregistration_count_;
  static std::atomic<uint64_t> publisher_creation_count_global_;

  template<typename MsgT>
  typename PublisherT<MsgT>::SharedPtr GetOrCreatePublisher(
    const int64_t sensor_idx, const std::string & message_type, const std::string & channel,
    std::vector<typename PublisherT<MsgT>::SharedPtr> * pubs)
  {
    size_t bounded_index = 0;
    if (!ValidSensorIndex(sensor_idx, max_sensor_index_, &bounded_index)) {
      RCLCPP_ERROR_STREAM_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Rejecting " << message_type << " sensor index " << sensor_idx <<
          " (configured maximum: " << max_sensor_index_ << ")");
      return typename PublisherT<MsgT>::SharedPtr();
    }

    bool created = false;
    const auto publisher = GetOrCreateBoundedSlot<typename PublisherT<MsgT>::SharedPtr>(
      sensor_idx, max_sensor_index_, true, pubs,
      [this, channel](const size_t index) {
        const std::string sensor_channel =
        multi_sensor_ ? channel + std::to_string(index) : channel;
        if (sensor_data_qos_) {
          return this->create_publisher<MsgT>(sensor_channel, rclcpp::SensorDataQoS());
        }
        return this->create_publisher<MsgT>(sensor_channel, rclcpp::SystemDefaultsQoS());
      },
      &created);

    if (created) {
      ++publisher_creation_count_;
      ++publisher_creation_count_global_;
      RCLCPP_INFO_STREAM(this->get_logger(), "Creating sensor " << bounded_index);
      if (diagnostic_logging_) {
        RCLCPP_INFO_STREAM(
          this->get_logger(), "diagnostic publisher_created tracker=" << name_ <<
            " tracker_ptr=" << static_cast<void *>(this) << " remote_ptr=" <<
            static_cast<void *>(&vrpn_tracker_) << " message_type=" << message_type <<
            " sensor=" << bounded_index << " instance_publishers=" <<
            publisher_creation_count_ << " vector_sizes={pose:" << pose_pubs_.size() <<
            ",twist:" << twist_pubs_.size() << ",accel:" << accel_pubs_.size() << "}");
      }
    }
    return publisher;
  }

  builtin_interfaces::msg::Time GetTimestamp(struct timeval vrpn_timestamp);

  static void VRPN_CALLBACK HandlePose(void * tracker, const vrpn_TRACKERCB tracker_pose);
  static void VRPN_CALLBACK HandleTwist(void * tracker, const vrpn_TRACKERVELCB tracker_vel);
  static void VRPN_CALLBACK HandleAccel(void * tracker, const vrpn_TRACKERACCCB tracker_acc);

  friend class Client;
};

}  // namespace vrpn_mocap

#endif  // VRPN_MOCAP__TRACKER_HPP_
