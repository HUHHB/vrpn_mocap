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

#ifndef VRPN_MOCAP__DIAGNOSTICS_HPP_
#define VRPN_MOCAP__DIAGNOSTICS_HPP_

#include <cstdint>
#include <string>
#include <vector>

namespace vrpn_mocap
{

struct ProcessMetrics
{
  bool rss_available{false};
  uint64_t rss_kib{0};
  uint64_t anonymous_kib{0};
  uint64_t private_dirty_kib{0};
  uint64_t vm_rss_kib{0};
  uint64_t vm_size_kib{0};
  uint64_t rss_anon_kib{0};
  size_t status_threads{0};
  size_t fd_count{0};
  size_t task_count{0};
  std::vector<std::string> rmw_libraries;
};

ProcessMetrics ParseProcessMetrics(
  const std::string & smaps_rollup, const std::string & status,
  size_t fd_count, size_t task_count);
std::vector<std::string> ParseLoadedRmwLibraries(const std::string & maps);
ProcessMetrics ReadProcessMetrics(const std::string & proc_directory = "/proc/self");

enum class WatchdogAction
{
  kOk,
  kWarn,
  kShutdown
};

struct WatchdogDecision
{
  WatchdogAction action{WatchdogAction::kOk};
  bool emit_warning{false};
  bool request_shutdown{false};
};

class RssWatchdog
{
public:
  RssWatchdog(uint64_t warning_kib, uint64_t shutdown_kib);
  WatchdogDecision Observe(uint64_t rss_kib);

  uint64_t warning_kib() const {return warning_kib_;}
  uint64_t shutdown_kib() const {return shutdown_kib_;}

private:
  uint64_t warning_kib_;
  uint64_t shutdown_kib_;
  bool warning_emitted_{false};
  bool shutdown_requested_{false};
};

}  // namespace vrpn_mocap

#endif  // VRPN_MOCAP__DIAGNOSTICS_HPP_
