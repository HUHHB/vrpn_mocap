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

#include <stdexcept>
#include <string>

#include "vrpn_mocap/diagnostics.hpp"

TEST(ProcessMetrics, ParsesRequiredProcFields)
{
  const std::string smaps =
    "Rss:               22000 kB\n"
    "Private_Dirty:      1234 kB\n"
    "Anonymous:          5678 kB\n";
  const std::string status =
    "VmSize:\t  40000 kB\n"
    "VmRSS:\t   21000 kB\n"
    "RssAnon:\t  5000 kB\n"
    "Threads:\t7\n";
  const auto metrics = vrpn_mocap::ParseProcessMetrics(smaps, status, 12, 7);

  EXPECT_TRUE(metrics.rss_available);
  EXPECT_EQ(22000u, metrics.rss_kib);
  EXPECT_EQ(5678u, metrics.anonymous_kib);
  EXPECT_EQ(1234u, metrics.private_dirty_kib);
  EXPECT_EQ(21000u, metrics.vm_rss_kib);
  EXPECT_EQ(40000u, metrics.vm_size_kib);
  EXPECT_EQ(5000u, metrics.rss_anon_kib);
  EXPECT_EQ(7u, metrics.status_threads);
  EXPECT_EQ(12u, metrics.fd_count);
  EXPECT_EQ(7u, metrics.task_count);
}

TEST(ProcessMetrics, FindsLoadedRmwSharedLibrariesOnce)
{
  const std::string maps =
    "7f00 r-xp 0000 00:00 0 /opt/ros/foxy/lib/librmw_implementation.so\n"
    "7f01 r--p 0000 00:00 0 /opt/ros/foxy/lib/librmw_fastrtps_cpp.so\n"
    "7f02 r-xp 0000 00:00 0 /opt/ros/foxy/lib/librmw_fastrtps_cpp.so\n";
  const auto libraries = vrpn_mocap::ParseLoadedRmwLibraries(maps);
  ASSERT_EQ(2u, libraries.size());
  EXPECT_EQ("librmw_fastrtps_cpp.so", libraries.at(0));
  EXPECT_EQ("librmw_implementation.so", libraries.at(1));
}

TEST(RssWatchdog, WarnsAndRequestsShutdownOnlyOnce)
{
  vrpn_mocap::RssWatchdog watchdog(512u * 1024u, 1024u * 1024u);
  EXPECT_EQ(vrpn_mocap::WatchdogAction::kOk, watchdog.Observe(511u * 1024u).action);

  const auto warning = watchdog.Observe(512u * 1024u);
  EXPECT_EQ(vrpn_mocap::WatchdogAction::kWarn, warning.action);
  EXPECT_TRUE(warning.emit_warning);
  EXPECT_FALSE(watchdog.Observe(600u * 1024u).emit_warning);

  const auto shutdown = watchdog.Observe(1024u * 1024u);
  EXPECT_EQ(vrpn_mocap::WatchdogAction::kShutdown, shutdown.action);
  EXPECT_TRUE(shutdown.request_shutdown);
  EXPECT_FALSE(watchdog.Observe(1100u * 1024u).request_shutdown);
}

TEST(RssWatchdog, RejectsInvalidThresholds)
{
  EXPECT_THROW(vrpn_mocap::RssWatchdog(0, 1024), std::invalid_argument);
  EXPECT_THROW(vrpn_mocap::RssWatchdog(1024, 1024), std::invalid_argument);
}
