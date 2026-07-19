// MIT License
//
// Copyright (c) 2022 Alvin Sun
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

#ifndef VRPN_MOCAP__LIFECYCLE_HPP_
#define VRPN_MOCAP__LIFECYCLE_HPP_

#include <algorithm>
#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace vrpn_mocap
{

/**
 * Register callbacks once and unregister every successful registration once.
 * The guard must be reset before the callback source is destroyed.
 */
class CallbackRegistrations
{
public:
  using Operation = std::function<int ()>;

  CallbackRegistrations() = default;
  ~CallbackRegistrations();

  CallbackRegistrations(const CallbackRegistrations &) = delete;
  CallbackRegistrations & operator=(const CallbackRegistrations &) = delete;

  bool Register(
    const std::string & message_type, const Operation & register_operation,
    const Operation & unregister_operation);
  size_t Reset();

  size_t size() const {return registrations_.size();}
  std::vector<std::string> message_types() const;

private:
  struct Registration
  {
    std::string message_type;
    Operation unregister_operation;
  };

  std::vector<Registration> registrations_;
};

inline bool TrackerNameAllowed(
  const std::string & tracker_name, const std::vector<std::string> & allowlist,
  const std::vector<std::string> & blacklist)
{
  if (std::find(blacklist.begin(), blacklist.end(), tracker_name) != blacklist.end()) {
    return false;
  }
  return allowlist.empty() ||
         std::find(allowlist.begin(), allowlist.end(), tracker_name) != allowlist.end();
}

/**
 * Construct at most one tracker for an allowed raw VRPN sender name.
 * Construction happens before insertion so a throwing factory cannot leave an
 * empty map entry that blocks a later retry.
 */
template<typename MapT, typename FactoryT>
bool AddTrackerIfAllowed(
  MapT * trackers, const std::vector<std::string> & allowlist,
  const std::vector<std::string> & blacklist, const std::string & tracker_name,
  FactoryT factory)
{
  if (!TrackerNameAllowed(tracker_name, allowlist, blacklist) ||
    trackers->count(tracker_name) != 0)
  {
    return false;
  }

  typename MapT::mapped_type tracker = factory(tracker_name);
  if (!tracker) {
    return false;
  }
  return trackers->emplace(tracker_name, std::move(tracker)).second;
}

inline bool ValidSensorIndex(
  const int64_t sensor_index, const size_t max_sensor_index, size_t * bounded_index)
{
  if (sensor_index < 0 || static_cast<uint64_t>(sensor_index) > max_sensor_index) {
    return false;
  }
  *bounded_index = static_cast<size_t>(sensor_index);
  return true;
}

/**
 * Testable bounded form of the lazy publisher-slot behavior.
 */
template<typename SlotT, typename FactoryT>
SlotT GetOrCreateBoundedSlot(
  const int64_t sensor_index, const size_t max_sensor_index, const bool enabled,
  std::vector<SlotT> * slots, FactoryT factory, bool * created = nullptr)
{
  if (created != nullptr) {
    *created = false;
  }
  size_t bounded_index = 0;
  if (!enabled || !ValidSensorIndex(sensor_index, max_sensor_index, &bounded_index)) {
    return SlotT();
  }
  if (slots->size() <= bounded_index) {
    slots->resize(bounded_index + 1);
  }
  if (!slots->at(bounded_index)) {
    slots->at(bounded_index) = factory(bounded_index);
    if (created != nullptr && slots->at(bounded_index)) {
      *created = true;
    }
  }
  return slots->at(bounded_index);
}

}  // namespace vrpn_mocap

#endif  // VRPN_MOCAP__LIFECYCLE_HPP_
