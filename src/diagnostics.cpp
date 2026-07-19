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

#include "vrpn_mocap/diagnostics.hpp"

#include <dirent.h>

#include <algorithm>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace vrpn_mocap
{
namespace
{

bool ReadUnsignedField(
  const std::string & text, const std::string & requested_key, uint64_t * value)
{
  std::istringstream input(text);
  std::string line;
  while (std::getline(input, line)) {
    const size_t colon = line.find(':');
    if (colon == std::string::npos || line.substr(0, colon) != requested_key) {
      continue;
    }
    std::istringstream field(line.substr(colon + 1));
    uint64_t parsed = 0;
    if (field >> parsed) {
      *value = parsed;
      return true;
    }
  }
  return false;
}

std::string ReadFile(const std::string & path)
{
  std::ifstream stream(path);
  if (!stream) {
    return std::string();
  }
  std::ostringstream contents;
  contents << stream.rdbuf();
  return contents.str();
}

size_t CountDirectoryEntries(const std::string & path)
{
  DIR * directory = opendir(path.c_str());
  if (directory == nullptr) {
    return 0;
  }
  size_t count = 0;
  while (const dirent * entry = readdir(directory)) {
    const std::string name(entry->d_name);
    if (name != "." && name != "..") {
      ++count;
    }
  }
  closedir(directory);
  return count;
}

}  // namespace

ProcessMetrics ParseProcessMetrics(
  const std::string & smaps_rollup, const std::string & status,
  const size_t fd_count, const size_t task_count)
{
  ProcessMetrics result;
  result.rss_available = ReadUnsignedField(smaps_rollup, "Rss", &result.rss_kib);
  ReadUnsignedField(smaps_rollup, "Anonymous", &result.anonymous_kib);
  ReadUnsignedField(smaps_rollup, "Private_Dirty", &result.private_dirty_kib);
  ReadUnsignedField(status, "VmRSS", &result.vm_rss_kib);
  ReadUnsignedField(status, "VmSize", &result.vm_size_kib);
  ReadUnsignedField(status, "RssAnon", &result.rss_anon_kib);
  uint64_t status_threads = 0;
  ReadUnsignedField(status, "Threads", &status_threads);
  result.status_threads = static_cast<size_t>(status_threads);
  result.fd_count = fd_count;
  result.task_count = task_count;
  if (!result.rss_available && result.vm_rss_kib != 0) {
    result.rss_available = true;
    result.rss_kib = result.vm_rss_kib;
  }
  return result;
}

std::vector<std::string> ParseLoadedRmwLibraries(const std::string & maps)
{
  std::vector<std::string> libraries;
  std::istringstream input(maps);
  std::string line;
  while (std::getline(input, line)) {
    const size_t marker = line.find("/librmw_");
    if (marker == std::string::npos) {
      continue;
    }
    const std::string path = line.substr(marker + 1);
    if (path.find(".so") == std::string::npos ||
      std::find(libraries.begin(), libraries.end(), path) != libraries.end())
    {
      continue;
    }
    libraries.push_back(path);
  }
  std::sort(libraries.begin(), libraries.end());
  return libraries;
}

ProcessMetrics ReadProcessMetrics(const std::string & proc_directory)
{
  ProcessMetrics result = ParseProcessMetrics(
    ReadFile(proc_directory + "/smaps_rollup"), ReadFile(proc_directory + "/status"),
    CountDirectoryEntries(proc_directory + "/fd"),
    CountDirectoryEntries(proc_directory + "/task"));
  result.rmw_libraries = ParseLoadedRmwLibraries(ReadFile(proc_directory + "/maps"));
  return result;
}

RssWatchdog::RssWatchdog(const uint64_t warning_kib, const uint64_t shutdown_kib)
: warning_kib_(warning_kib), shutdown_kib_(shutdown_kib)
{
  if (warning_kib_ == 0 || shutdown_kib_ <= warning_kib_) {
    throw std::invalid_argument("RSS watchdog thresholds must satisfy 0 < warning < shutdown");
  }
}

WatchdogDecision RssWatchdog::Observe(const uint64_t rss_kib)
{
  WatchdogDecision decision;
  if (rss_kib >= shutdown_kib_) {
    decision.action = WatchdogAction::kShutdown;
    decision.request_shutdown = !shutdown_requested_;
    shutdown_requested_ = true;
    return decision;
  }
  if (rss_kib >= warning_kib_) {
    decision.action = WatchdogAction::kWarn;
    decision.emit_warning = !warning_emitted_;
    warning_emitted_ = true;
  }
  return decision;
}

}  // namespace vrpn_mocap
