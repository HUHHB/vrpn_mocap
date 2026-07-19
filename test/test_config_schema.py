#!/usr/bin/env python3
# MIT License
#
# Copyright (c) 2026 MoCap2Real contributors
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

"""Offline schema checks for default and containment launch configurations."""

import pathlib
import sys

import yaml


NODE_KEY = "/vrpn_mocap/vrpn_mocap_client_node"
COMMON_KEYS = {
    "frame_id",
    "update_freq",
    "refresh_freq",
    "multi_sensor",
    "sensor_data_qos",
    "use_vrpn_timestamps",
    "publish_pose",
    "publish_twist",
    "publish_accel",
    "max_sensor_index",
    "diagnostic_logging",
    "diagnostic_interval_sec",
    "rss_watchdog_enabled",
    "rss_warning_mib",
    "rss_shutdown_mib",
}


def parameters(path: pathlib.Path) -> dict:
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    assert set(document) == {NODE_KEY}
    result = document[NODE_KEY]["ros__parameters"]
    assert COMMON_KEYS <= set(result)
    return result


def main() -> None:
    source = pathlib.Path(sys.argv[1])
    default = parameters(source / "config" / "client.yaml")
    containment = parameters(source / "config" / "client_containment.yaml")

    assert "tracker_allowlist" not in default
    assert default["server"] == "localhost"
    assert default["port"] == 3883
    assert default["publish_pose"] is True
    assert default["publish_twist"] is True
    assert default["publish_accel"] is True

    assert containment["tracker_allowlist"] == ["g1_body", "g1_pelvis_calib"]
    assert "server" not in containment
    assert "port" not in containment
    assert containment["publish_pose"] is True
    assert containment["publish_twist"] is False
    assert containment["publish_accel"] is False
    assert containment["max_sensor_index"] == 64
    assert containment["rss_warning_mib"] == 512
    assert containment["rss_shutdown_mib"] == 1024

    default_launch = yaml.safe_load(
        (source / "launch" / "client.launch.yaml").read_text(encoding="utf-8")
    )
    containment_launch = yaml.safe_load(
        (source / "launch" / "client_containment.launch.yaml").read_text(
            encoding="utf-8"
        )
    )
    assert "client.yaml" in str(default_launch)
    assert "client_containment.yaml" in str(containment_launch)


if __name__ == "__main__":
    main()
