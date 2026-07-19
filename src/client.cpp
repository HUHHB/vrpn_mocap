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

#include "vrpn_mocap/client.hpp"

#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "vrpn_mocap/lifecycle.hpp"

namespace vrpn_mocap
{

using namespace std::chrono_literals;

const std::vector<std::string> tracker_name_blacklist_({"VRPN Control"});

Client::Client(const std::string & name)
: Node(name),
  frame_id_(declare_parameter("frame_id", "world")),
  connection_host_(ParseHost()),
  connection_(MakeConnection(connection_host_))
{
  this->declare_parameter("multi_sensor", false);
  this->declare_parameter("sensor_data_qos", true);
  this->declare_parameter("use_vrpn_timestamps", false);
  this->declare_parameter("publish_pose", true);
  this->declare_parameter("publish_twist", true);
  this->declare_parameter("publish_accel", true);
  this->declare_parameter<int64_t>("max_sensor_index", 64);
  this->declare_parameter("diagnostic_logging", false);
  tracker_allowlist_ =
    this->declare_parameter<std::vector<std::string>>(
    "tracker_allowlist", std::vector<std::string>());
  diagnostic_logging_ = this->get_parameter("diagnostic_logging").as_bool();

  const int64_t max_sensor_index = this->get_parameter("max_sensor_index").as_int();
  constexpr int64_t absolute_max_sensor_index = 4096;
  if (max_sensor_index < 0 || max_sensor_index > absolute_max_sensor_index) {
    throw std::invalid_argument("max_sensor_index must be between 0 and 4096");
  }

  const double refresh_freq = this->declare_parameter("refresh_freq", 1.);
  refresh_timer_ =
    this->create_wall_timer(1s / refresh_freq, std::bind(&Client::RefreshConnection, this));

  const double update_freq = this->declare_parameter("update_freq", 100.);
  mainloop_timer_ = this->create_wall_timer(1s / update_freq, std::bind(&Client::MainLoop, this));

  rss_watchdog_enabled_ = this->declare_parameter("rss_watchdog_enabled", true);
  const int64_t warning_mib = this->declare_parameter<int64_t>("rss_warning_mib", 512);
  const int64_t shutdown_mib = this->declare_parameter<int64_t>("rss_shutdown_mib", 1024);
  if (warning_mib <= 0 || shutdown_mib <= warning_mib) {
    throw std::invalid_argument("RSS thresholds must satisfy 0 < warning < shutdown");
  }
  rss_watchdog_.reset(
    new RssWatchdog(
      static_cast<uint64_t>(warning_mib) * 1024,
      static_cast<uint64_t>(shutdown_mib) * 1024));
  const double diagnostic_interval = this->declare_parameter("diagnostic_interval_sec", 5.0);
  if (diagnostic_interval <= 0.0) {
    throw std::invalid_argument("diagnostic_interval_sec must be positive");
  }
  diagnostic_timer_ = this->create_wall_timer(
    std::chrono::duration<double>(diagnostic_interval),
    std::bind(&Client::DiagnosticTick, this));
}

std::string Client::ParseHost()
{
  const std::string server = this->declare_parameter("server", "");
  const int port = this->declare_parameter("port", 0);
  if (server.empty() || port == 0) {
    RCLCPP_ERROR(this->get_logger(), "server or port invalid");
  }

  return server + ":" + std::to_string(port);
}

std::shared_ptr<vrpn_Connection> Client::MakeConnection(const std::string & host)
{
  vrpn_Connection * connection = vrpn_get_connection_by_name(host.c_str());
  if (connection == nullptr) {
    throw std::runtime_error("failed to create VRPN connection for " + host);
  }
  return std::shared_ptr<vrpn_Connection>(
    connection, [](vrpn_Connection * pointer) {
      if (pointer != nullptr) {
        pointer->removeReference();
      }
    });
}

void Client::RefreshConnection()
{
  ++refresh_cycle_count_;
  size_t discovered_sender_count = 0;
  size_t allowed_sender_count = 0;
  size_t filtered_sender_count = 0;
  for (int i = 0; connection_->sender_name(i); i++) {
    const std::string tracker_name = connection_->sender_name(i);
    ++discovered_sender_count;
    if (TrackerNameAllowed(tracker_name, tracker_allowlist_, tracker_name_blacklist_)) {
      ++allowed_sender_count;
    } else {
      ++filtered_sender_count;
    }
    AddTrackerIfAllowed(
      &trackers_, tracker_allowlist_, tracker_name_blacklist_, tracker_name,
      [this](const std::string & allowed_name) {
        return Tracker::private_make_shared(*this, allowed_name, connection_);
      });
  }
  discovered_sender_count_ = discovered_sender_count;
  allowed_sender_count_ = allowed_sender_count;
  filtered_sender_count_ = filtered_sender_count;
}

void Client::MainLoop()
{
  connection_->mainloop();

  if (!connection_->doing_okay()) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000, "VRPN connection is bad");
  }

  for (const auto & tracker : trackers_) {
    tracker.second->MainLoop();
    if (!rclcpp::ok()) {
      return;
    }
  }
}

void Client::DiagnosticTick()
{
  const ProcessMetrics metrics = ReadProcessMetrics();

  // Make the watchdog decision before constructing the larger diagnostic log.
  // This keeps the shutdown path short if the process is already under memory
  // pressure.
  if (rss_watchdog_enabled_ && !metrics.rss_available) {
    ++rss_metric_failure_count_;
    RCLCPP_ERROR_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "RSS watchdog could not read process memory metrics");
    constexpr uint32_t maximum_metric_failures = 3;
    if (rss_metric_failure_count_ >= maximum_metric_failures) {
      RCLCPP_ERROR(
        this->get_logger(),
        "RSS watchdog metrics unavailable for three consecutive checks; requesting shutdown");
      rclcpp::shutdown();
      return;
    }
  } else if (rss_watchdog_enabled_) {
    rss_metric_failure_count_ = 0;
    const WatchdogDecision decision = rss_watchdog_->Observe(metrics.rss_kib);
    if (decision.emit_warning) {
      RCLCPP_WARN_STREAM(
        this->get_logger(), "RSS watchdog warning: rss_kib=" << metrics.rss_kib <<
          " warning_kib=" << rss_watchdog_->warning_kib());
    }
    if (decision.request_shutdown) {
      RCLCPP_ERROR_STREAM(
        this->get_logger(), "RSS watchdog requesting normal shutdown: rss_kib=" <<
          metrics.rss_kib << " shutdown_kib=" << rss_watchdog_->shutdown_kib());
      rclcpp::shutdown();
      return;
    }
  }

  if (diagnostic_logging_) {
    const TrackerLifecycleStats tracker_stats = Tracker::GetLifecycleStats();
    std::ostringstream rmw_libraries;
    for (size_t i = 0; i < metrics.rmw_libraries.size(); ++i) {
      if (i != 0) {
        rmw_libraries << ',';
      }
      rmw_libraries << metrics.rmw_libraries.at(i);
    }
    RCLCPP_INFO_STREAM(
      this->get_logger(), "diagnostic process pid=" << getpid() << " refresh_cycles=" <<
        refresh_cycle_count_ << " vrpn_endpoint=" << connection_host_ << " vrpn_connected=" <<
        static_cast<bool>(connection_->connected()) << " vrpn_doing_okay=" <<
        static_cast<bool>(connection_->doing_okay()) << " discovered_senders=" <<
        discovered_sender_count_ << " allowed_senders=" << allowed_sender_count_ <<
        " filtered_senders=" << filtered_sender_count_ << " tracker_map_size=" <<
        trackers_.size() <<
        " tracker_counts={constructed:" << tracker_stats.constructed << ",destroyed:" <<
        tracker_stats.destroyed << ",live:" << tracker_stats.live <<
        "} callback_counts={registered:" << tracker_stats.callbacks_registered <<
        ",unregistered:" << tracker_stats.callbacks_unregistered << ",active:" <<
        tracker_stats.callbacks_registered - tracker_stats.callbacks_unregistered <<
        "} publishers_created=" << tracker_stats.publishers_created << " rss_kib=" <<
        metrics.rss_kib << " anonymous_kib=" << metrics.anonymous_kib <<
        " private_dirty_kib=" << metrics.private_dirty_kib << " fd_count=" <<
        metrics.fd_count << " status_threads=" << metrics.status_threads << " task_count=" <<
        metrics.task_count << " rmw=" << rmw_libraries.str());
  }
}

}  // namespace vrpn_mocap
