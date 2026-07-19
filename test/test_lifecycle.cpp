// MIT License
//
// Copyright (c) 2026 MoCap2Real contributors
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

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "vrpn_mocap/bounded_tracker_remote.hpp"
#include "vrpn_mocap/lifecycle.hpp"
#include "vrpn_mocap/tracker.hpp"

namespace
{

struct FakeTracker
{
  FakeTracker() {++live;}
  ~FakeTracker() {--live;}
  static int live;
};

int FakeTracker::live = 0;

class ExposedTrackerServer : public vrpn_Tracker_Server
{
public:
  ExposedTrackerServer(
    const char * name, vrpn_Connection * connection, const unsigned sensors)
  : vrpn_Tracker_Server(name, connection, sensors) {}

  vrpn_int32 position_message_id() const {return position_m_id;}
  vrpn_int32 sender_id() const {return d_sender_id;}
};

class DestructionTestTracker : public vrpn_mocap::Tracker
{
public:
  DestructionTestTracker(
    const rclcpp::Node & base_node, const std::string & name,
    const std::shared_ptr<vrpn_Connection> & connection)
  : vrpn_mocap::Tracker(base_node, name, connection) {}
};

void VRPN_CALLBACK CountPose(void * userdata, const vrpn_TRACKERCB)
{
  int * count = static_cast<int *>(userdata);
  ++(*count);
}

TEST(TrackerDiscovery, AllowlistDuplicateAndRefreshStayBounded)
{
  using TrackerMap = std::unordered_map<std::string, std::unique_ptr<FakeTracker>>;
  TrackerMap trackers;
  const std::vector<std::string> allowlist{"g1_body", "g1_pelvis_calib"};
  const std::vector<std::string> blacklist{"VRPN Control"};
  const std::vector<std::string> discovered{
    "g1_body", "noise", "g1_pelvis_calib", "VRPN Control", "g1_body"};
  int factory_calls = 0;
  const auto factory = [&factory_calls](const std::string &) {
      ++factory_calls;
      return std::unique_ptr<FakeTracker>(new FakeTracker());
    };

  for (int refresh = 0; refresh < 1000; ++refresh) {
    for (const auto & name : discovered) {
      vrpn_mocap::AddTrackerIfAllowed(
        &trackers, allowlist, blacklist, name, factory);
    }
    EXPECT_EQ(2u, trackers.size());
    EXPECT_EQ(2, FakeTracker::live);
  }

  EXPECT_EQ(2, factory_calls);
  EXPECT_EQ(1u, trackers.count("g1_body"));
  EXPECT_EQ(1u, trackers.count("g1_pelvis_calib"));
  EXPECT_EQ(0u, trackers.count("noise"));
  trackers.clear();
  EXPECT_EQ(0, FakeTracker::live);
}

TEST(TrackerDiscovery, EmptyAllowlistPreservesUpstreamSelection)
{
  const std::vector<std::string> empty;
  const std::vector<std::string> blacklist{"VRPN Control"};
  EXPECT_TRUE(vrpn_mocap::TrackerNameAllowed("arbitrary_tracker", empty, blacklist));
  EXPECT_FALSE(vrpn_mocap::TrackerNameAllowed("VRPN Control", empty, blacklist));
}

TEST(CallbackRegistrations, DestructorUnregistersSuccessfulHandlersOnce)
{
  int registered = 0;
  int unregistered = 0;
  {
    vrpn_mocap::CallbackRegistrations callbacks;
    EXPECT_TRUE(
      callbacks.Register(
        "pose", [&registered]() {return ++registered, 0;},
        [&unregistered]() {return ++unregistered, 0;}));
    EXPECT_EQ(1u, callbacks.size());
  }
  EXPECT_EQ(1, registered);
  EXPECT_EQ(1, unregistered);
}

TEST(TrackerLifecycle, RealTrackerDestructorUnregistersPoseHandler)
{
  if (!rclcpp::ok()) {
    int argc = 0;
    char ** argv = nullptr;
    rclcpp::init(argc, argv);
  }

  rclcpp::Node base_node("tracker_destructor_test_base");
  base_node.declare_parameter("multi_sensor", false);
  base_node.declare_parameter("frame_id", "world");
  base_node.declare_parameter("sensor_data_qos", true);
  base_node.declare_parameter("use_vrpn_timestamps", false);
  base_node.declare_parameter("publish_pose", true);
  base_node.declare_parameter("publish_twist", false);
  base_node.declare_parameter("publish_accel", false);
  base_node.declare_parameter("diagnostic_logging", false);
  base_node.declare_parameter<int64_t>("max_sensor_index", 64);

  const auto remove_reference = [](vrpn_Connection * connection) {
      if (connection != nullptr) {
        connection->removeReference();
      }
    };
  const std::shared_ptr<vrpn_Connection> connection(
    vrpn_create_server_connection("loopback:"), remove_reference);
  ASSERT_TRUE(connection);

  const auto before = vrpn_mocap::Tracker::GetLifecycleStats();
  {
    DestructionTestTracker tracker(base_node, "destructor_test_tracker", connection);
    const auto during = vrpn_mocap::Tracker::GetLifecycleStats();
    EXPECT_EQ(before.constructed + 1, during.constructed);
    EXPECT_EQ(before.live + 1, during.live);
    EXPECT_EQ(before.callbacks_registered + 1, during.callbacks_registered);
  }
  const auto after = vrpn_mocap::Tracker::GetLifecycleStats();
  EXPECT_EQ(before.destroyed + 1, after.destroyed);
  EXPECT_EQ(before.live, after.live);
  EXPECT_EQ(before.callbacks_unregistered + 1, after.callbacks_unregistered);
}

TEST(CallbackRegistrations, FailedRegistrationIsNotUnregistered)
{
  int unregistered = 0;
  {
    vrpn_mocap::CallbackRegistrations callbacks;
    EXPECT_FALSE(
      callbacks.Register(
        "pose", []() {return -1;},
        [&unregistered]() {return ++unregistered, 0;}));
    EXPECT_EQ(0u, callbacks.size());
  }
  EXPECT_EQ(0, unregistered);
}

TEST(CallbackRegistrations, ResetReportsOnlySuccessfulUnregistrations)
{
  vrpn_mocap::CallbackRegistrations callbacks;
  EXPECT_TRUE(callbacks.Register("pose", []() {return 0;}, []() {return -1;}));
  EXPECT_EQ(0u, callbacks.Reset());
  EXPECT_EQ(0u, callbacks.size());
}

TEST(PublisherSlots, PoseOnlyNeverCreatesTwistOrAccelSlots)
{
  using Slot = std::shared_ptr<int>;
  std::vector<Slot> pose;
  std::vector<Slot> twist;
  std::vector<Slot> accel;
  int pose_creations = 0;
  int twist_creations = 0;
  int accel_creations = 0;

  const auto pose_slot = vrpn_mocap::GetOrCreateBoundedSlot<Slot>(
    0, 64, true, &pose,
    [&pose_creations](size_t) {++pose_creations; return std::make_shared<int>(1);});
  const auto twist_slot = vrpn_mocap::GetOrCreateBoundedSlot<Slot>(
    0, 64, false, &twist,
    [&twist_creations](size_t) {++twist_creations; return std::make_shared<int>(1);});
  const auto accel_slot = vrpn_mocap::GetOrCreateBoundedSlot<Slot>(
    0, 64, false, &accel,
    [&accel_creations](size_t) {++accel_creations; return std::make_shared<int>(1);});

  EXPECT_TRUE(pose_slot);
  EXPECT_FALSE(twist_slot);
  EXPECT_FALSE(accel_slot);
  EXPECT_EQ(1, pose_creations);
  EXPECT_EQ(0, twist_creations);
  EXPECT_EQ(0, accel_creations);
  EXPECT_EQ(1u, pose.size());
  EXPECT_TRUE(twist.empty());
  EXPECT_TRUE(accel.empty());
}

TEST(PublisherSlots, InvalidSensorIndicesFailClosedWithoutResize)
{
  using Slot = std::shared_ptr<int>;
  std::vector<Slot> slots;
  int creations = 0;
  const auto factory = [&creations](size_t) {
      ++creations;
      return std::make_shared<int>(1);
    };

  EXPECT_FALSE(vrpn_mocap::GetOrCreateBoundedSlot<Slot>(-1, 64, true, &slots, factory));
  EXPECT_FALSE(vrpn_mocap::GetOrCreateBoundedSlot<Slot>(65, 64, true, &slots, factory));
  EXPECT_FALSE(
    vrpn_mocap::GetOrCreateBoundedSlot<Slot>(
      INT32_MAX, 64, true, &slots, factory));
  EXPECT_TRUE(slots.empty());
  EXPECT_EQ(0, creations);

  EXPECT_TRUE(vrpn_mocap::GetOrCreateBoundedSlot<Slot>(64, 64, true, &slots, factory));
  EXPECT_EQ(65u, slots.size());
  EXPECT_EQ(1, creations);
}

TEST(BoundedTrackerRemote, SensorRangeIsInclusiveAndSigned)
{
  EXPECT_FALSE(vrpn_mocap::BoundedTrackerRemote::SensorIndexInRange(-1, 64));
  EXPECT_TRUE(vrpn_mocap::BoundedTrackerRemote::SensorIndexInRange(0, 64));
  EXPECT_TRUE(vrpn_mocap::BoundedTrackerRemote::SensorIndexInRange(64, 64));
  EXPECT_FALSE(vrpn_mocap::BoundedTrackerRemote::SensorIndexInRange(65, 64));
  EXPECT_FALSE(vrpn_mocap::BoundedTrackerRemote::SensorIndexInRange(INT32_MAX, 64));
}

TEST(BoundedTrackerRemote, LoopbackPreflightStopsVrpnInternalExpansion)
{
  const auto remove_reference = [](vrpn_Connection * connection) {
      if (connection != nullptr) {
        connection->removeReference();
      }
    };
  const std::shared_ptr<vrpn_Connection> connection(
    vrpn_create_server_connection("loopback:"), remove_reference);
  ASSERT_TRUE(connection);

  vrpn_Tracker_Server server("bounded_gate_test", connection.get(), 10);
  vrpn_mocap::BoundedTrackerRemote remote(
    "bounded_gate_test", connection.get(), 2);
  int pose_callbacks = 0;
  ASSERT_EQ(0, remote.register_change_handler(&pose_callbacks, &CountPose));
  const size_t initial_capacity = remote.sensor_callback_capacity();

  struct timeval timestamp;
  vrpn_gettimeofday(&timestamp, nullptr);
  const vrpn_float64 position[3] = {0.0, 0.0, 0.0};
  const vrpn_float64 quaternion[4] = {0.0, 0.0, 0.0, 1.0};
  // Loopback dispatch is synchronous; the fail-closed preflight propagates -1.
  ASSERT_EQ(-1, server.report_pose(3, timestamp, position, quaternion));
  for (int cycle = 0; cycle < 5; ++cycle) {
    server.mainloop();
    remote.mainloop();
  }

  ASSERT_TRUE(remote.has_fault());
  const auto fault = remote.fault();
  EXPECT_EQ(vrpn_mocap::BoundedTrackerRemote::FaultReason::kSensorOutOfRange, fault.reason);
  EXPECT_EQ(3, fault.sensor);
  EXPECT_EQ(0, pose_callbacks);
  EXPECT_EQ(initial_capacity, remote.sensor_callback_capacity());
}

TEST(BoundedTrackerRemote, LoopbackPreflightAllowsValidSensor)
{
  const auto remove_reference = [](vrpn_Connection * connection) {
      if (connection != nullptr) {
        connection->removeReference();
      }
    };
  const std::shared_ptr<vrpn_Connection> connection(
    vrpn_create_server_connection("loopback:"), remove_reference);
  ASSERT_TRUE(connection);

  vrpn_Tracker_Server server("bounded_valid_test", connection.get(), 3);
  vrpn_mocap::BoundedTrackerRemote remote(
    "bounded_valid_test", connection.get(), 2);
  int pose_callbacks = 0;
  ASSERT_EQ(0, remote.register_change_handler(&pose_callbacks, &CountPose));

  struct timeval timestamp;
  vrpn_gettimeofday(&timestamp, nullptr);
  const vrpn_float64 position[3] = {0.0, 0.0, 0.0};
  const vrpn_float64 quaternion[4] = {0.0, 0.0, 0.0, 1.0};
  EXPECT_EQ(0, server.report_pose(2, timestamp, position, quaternion));
  EXPECT_FALSE(remote.has_fault());
  EXPECT_EQ(1, pose_callbacks);
}

TEST(BoundedTrackerRemote, ShortPosePayloadFailsBeforeConcreteDecoder)
{
  const auto remove_reference = [](vrpn_Connection * connection) {
      if (connection != nullptr) {
        connection->removeReference();
      }
    };
  const std::shared_ptr<vrpn_Connection> connection(
    vrpn_create_server_connection("loopback:"), remove_reference);
  ASSERT_TRUE(connection);

  ExposedTrackerServer server("bounded_short_test", connection.get(), 3);
  vrpn_mocap::BoundedTrackerRemote remote(
    "bounded_short_test", connection.get(), 2);
  const size_t initial_capacity = remote.sensor_callback_capacity();
  char payload[sizeof(vrpn_int32)];
  char * cursor = payload;
  vrpn_int32 remaining = sizeof(payload);
  ASSERT_EQ(0, vrpn_buffer(&cursor, &remaining, static_cast<vrpn_int32>(0)));

  struct timeval timestamp;
  vrpn_gettimeofday(&timestamp, nullptr);
  connection->pack_message(
    sizeof(payload), timestamp, server.position_message_id(), server.sender_id(), payload,
    vrpn_CONNECTION_RELIABLE);
  for (int cycle = 0; cycle < 5 && !remote.has_fault(); ++cycle) {
    connection->mainloop();
  }

  ASSERT_TRUE(remote.has_fault());
  EXPECT_EQ(
    vrpn_mocap::BoundedTrackerRemote::FaultReason::kShortPayload,
    remote.fault().reason);
  EXPECT_EQ(initial_capacity, remote.sensor_callback_capacity());
}

TEST(BoundedTrackerRemote, UnregisteredTwistAndAccelCallbacksRemainBounded)
{
  const auto remove_reference = [](vrpn_Connection * connection) {
      if (connection != nullptr) {
        connection->removeReference();
      }
    };
  const std::shared_ptr<vrpn_Connection> connection(
    vrpn_create_server_connection("loopback:"), remove_reference);
  ASSERT_TRUE(connection);

  vrpn_Tracker_Server server("bounded_pose_only_test", connection.get(), 10);
  vrpn_mocap::BoundedTrackerRemote remote(
    "bounded_pose_only_test", connection.get(), 8);
  int pose_callbacks = 0;
  ASSERT_EQ(0, remote.register_change_handler(&pose_callbacks, &CountPose));
  const size_t initial_capacity = remote.sensor_callback_capacity();

  struct timeval timestamp;
  vrpn_gettimeofday(&timestamp, nullptr);
  const vrpn_float64 vector[3] = {0.0, 0.0, 0.0};
  const vrpn_float64 quaternion[4] = {0.0, 0.0, 0.0, 1.0};

  // Every base-managed sensor-bearing wire handler shares the same preflight.
  EXPECT_EQ(-1, server.report_pose_velocity(9, timestamp, vector, quaternion, 1.0));
  EXPECT_EQ(-1, server.report_pose_acceleration(9, timestamp, vector, quaternion, 1.0));
  EXPECT_TRUE(remote.has_fault());
  EXPECT_EQ(
    vrpn_mocap::BoundedTrackerRemote::FaultReason::kSensorOutOfRange,
    remote.fault().reason);
  EXPECT_EQ(initial_capacity, remote.sensor_callback_capacity());
  EXPECT_EQ(0, pose_callbacks);
}

TEST(BoundedTrackerRemote, BaseOwnsWireHandlerLifecycleWithoutDuplicateUnregister)
{
  const auto remove_reference = [](vrpn_Connection * connection) {
      if (connection != nullptr) {
        connection->removeReference();
      }
    };
  const std::shared_ptr<vrpn_Connection> connection(
    vrpn_create_server_connection("loopback:"), remove_reference);
  ASSERT_TRUE(connection);

  testing::internal::CaptureStderr();
  {
    vrpn_mocap::BoundedTrackerRemote remote(
      "bounded_clean_destructor_test", connection.get(), 8);
  }
  const std::string stderr_output = testing::internal::GetCapturedStderr();
  EXPECT_EQ(std::string::npos, stderr_output.find("No such handler"));
}

}  // namespace
