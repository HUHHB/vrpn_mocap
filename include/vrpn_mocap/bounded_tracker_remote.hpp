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

#ifndef VRPN_MOCAP__BOUNDED_TRACKER_REMOTE_HPP_
#define VRPN_MOCAP__BOUNDED_TRACKER_REMOTE_HPP_

#include <atomic>
#include <cstddef>

#include "vrpn_Connection.h"
#include "vrpn_Tracker.h"

namespace vrpn_mocap
{

/**
 * vrpn_Tracker_Remote with an all-message preflight that rejects malformed
 * sensor-bearing reports before VRPN's own sensor callback array can resize.
 */
class BoundedTrackerRemote final : public vrpn_Tracker_Remote
{
public:
  enum class FaultReason
  {
    kNone = 0,
    kShortPayload,
    kSensorOutOfRange
  };

  struct Fault
  {
    FaultReason reason{FaultReason::kNone};
    vrpn_int32 sensor{-1};
    vrpn_int32 message_type{-1};
  };

  BoundedTrackerRemote(
    const char * name, vrpn_Connection * connection, size_t max_sensor_index,
    bool enable_pose_handler, bool enable_twist_handler, bool enable_accel_handler);

  bool has_fault() const;
  Fault fault() const;
  size_t sensor_callback_capacity() const {return num_sensor_callbacks;}

  static bool SensorIndexInRange(vrpn_int32 sensor, size_t max_sensor_index);

private:
  void RemoveDisabledHandler(
    bool enabled, vrpn_int32 message_type, vrpn_MESSAGEHANDLER handler,
    const char * message_name);

  static int VRPN_CALLBACK Preflight(void * userdata, vrpn_HANDLERPARAM parameter);
  void SetFault(FaultReason reason, vrpn_int32 sensor, vrpn_int32 message_type);

  const size_t max_sensor_index_;
  const bool enable_pose_handler_;
  const bool enable_twist_handler_;
  const bool enable_accel_handler_;
  std::atomic<FaultReason> fault_reason_{FaultReason::kNone};
  std::atomic<vrpn_int32> fault_sensor_{-1};
  std::atomic<vrpn_int32> fault_message_type_{-1};
};

}  // namespace vrpn_mocap

#endif  // VRPN_MOCAP__BOUNDED_TRACKER_REMOTE_HPP_
