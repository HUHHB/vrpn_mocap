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

#include "vrpn_mocap/bounded_tracker_remote.hpp"

#include <stdexcept>
#include <string>

#include "vrpn_Shared.h"

namespace vrpn_mocap
{

BoundedTrackerRemote::BoundedTrackerRemote(
  const char * name, vrpn_Connection * connection, const size_t max_sensor_index,
  const bool enable_pose_handler, const bool enable_twist_handler,
  const bool enable_accel_handler)
: vrpn_Tracker_Remote(name, connection),
  max_sensor_index_(max_sensor_index),
  enable_pose_handler_(enable_pose_handler),
  enable_twist_handler_(enable_twist_handler),
  enable_accel_handler_(enable_accel_handler)
{
  if (d_connection == nullptr) {
    throw std::runtime_error("cannot install sensor preflight without a VRPN connection");
  }
  if (register_autodeleted_handler(
      vrpn_ANY_TYPE, &BoundedTrackerRemote::Preflight, this, d_sender_id) != 0)
  {
    throw std::runtime_error("failed to install VRPN sensor preflight");
  }

  // vrpn_Tracker_Remote registers all three concrete wire handlers in its base
  // constructor. Remove disabled message types before any caller can enter a
  // connection mainloop. The installed VRPN 7.35 auto-deletion record is
  // private, so its destructor will harmlessly retry these exact unregisters.
  RemoveDisabledHandler(
    enable_pose_handler_, position_m_id, &vrpn_Tracker_Remote::handle_change_message, "pose");
  RemoveDisabledHandler(
    enable_twist_handler_, velocity_m_id,
    &vrpn_Tracker_Remote::handle_vel_change_message, "twist");
  RemoveDisabledHandler(
    enable_accel_handler_, accel_m_id,
    &vrpn_Tracker_Remote::handle_acc_change_message, "accel");
}

void BoundedTrackerRemote::RemoveDisabledHandler(
  const bool enabled, const vrpn_int32 message_type, const vrpn_MESSAGEHANDLER handler,
  const char * message_name)
{
  if (enabled) {
    return;
  }
  void * const base_remote = static_cast<vrpn_Tracker_Remote *>(this);
  if (d_connection->unregister_handler(
      message_type, handler, base_remote, d_sender_id) != 0)
  {
    throw std::runtime_error(
            std::string("failed to disable VRPN ") + message_name + " wire handler");
  }
}

bool BoundedTrackerRemote::has_fault() const
{
  return fault_reason_.load(std::memory_order_acquire) != FaultReason::kNone;
}

BoundedTrackerRemote::Fault BoundedTrackerRemote::fault() const
{
  Fault result;
  result.reason = fault_reason_.load(std::memory_order_acquire);
  result.sensor = fault_sensor_.load(std::memory_order_relaxed);
  result.message_type = fault_message_type_.load(std::memory_order_relaxed);
  return result;
}

bool BoundedTrackerRemote::SensorIndexInRange(
  const vrpn_int32 sensor, const size_t max_sensor_index)
{
  return sensor >= 0 && static_cast<size_t>(sensor) <= max_sensor_index;
}

int VRPN_CALLBACK BoundedTrackerRemote::Preflight(
  void * userdata, const vrpn_HANDLERPARAM parameter)
{
  BoundedTrackerRemote * remote = static_cast<BoundedTrackerRemote *>(userdata);
  const bool pose_or_transform =
    (remote->enable_pose_handler_ && parameter.type == remote->position_m_id) ||
    parameter.type == remote->unit2sensor_m_id;
  const bool velocity_or_acceleration =
    (remote->enable_twist_handler_ && parameter.type == remote->velocity_m_id) ||
    (remote->enable_accel_handler_ && parameter.type == remote->accel_m_id);
  const bool sensor_bearing = pose_or_transform || velocity_or_acceleration;
  if (!sensor_bearing) {
    return 0;
  }
  const vrpn_int32 minimum_payload_bytes = static_cast<vrpn_int32>(
    sizeof(vrpn_int32) +
    (pose_or_transform ? 7u : 8u) * sizeof(vrpn_float64));
  if (parameter.buffer == nullptr ||
    parameter.payload_len < minimum_payload_bytes)
  {
    remote->SetFault(FaultReason::kShortPayload, -1, parameter.type);
    return -1;
  }

  const char * cursor = parameter.buffer;
  const vrpn_int32 sensor = vrpn_unbuffer<vrpn_int32>(cursor);
  if (!SensorIndexInRange(sensor, remote->max_sensor_index_)) {
    remote->SetFault(FaultReason::kSensorOutOfRange, sensor, parameter.type);
    return -1;
  }
  return 0;
}

void BoundedTrackerRemote::SetFault(
  const FaultReason reason, const vrpn_int32 sensor, const vrpn_int32 message_type)
{
  if (has_fault()) {
    return;
  }
  fault_sensor_.store(sensor, std::memory_order_relaxed);
  fault_message_type_.store(message_type, std::memory_order_relaxed);
  fault_reason_.store(reason, std::memory_order_release);
}

}  // namespace vrpn_mocap
