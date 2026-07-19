# vrpn\_mocap

![rolling](https://github.com/alvinsunyixiao/vrpn_mocap/actions/workflows/rolling.yml/badge.svg)
![jazzy](https://github.com/alvinsunyixiao/vrpn_mocap/actions/workflows/jazzy.yml/badge.svg)
![iron](https://github.com/alvinsunyixiao/vrpn_mocap/actions/workflows/iron.yml/badge.svg)
![humble](https://github.com/alvinsunyixiao/vrpn_mocap/actions/workflows/humble.yml/badge.svg)
![foxy](https://github.com/alvinsunyixiao/vrpn_mocap/actions/workflows/foxy.yml/badge.svg)

ROS2 [VRPN](https://github.com/vrpn/vrpn) client built pirmarily to interface
with motion capture devices such as VICON and OptiTrack. A detailed list of
supported hardware can be found on
[vrpn wiki](https://github.com/vrpn/vrpn/wiki/Available-hardware-devices).

## Installation

#### Install From Binary Release
`sudo apt install ros-<rosdistro>-vrpn-mocap`

#### Build From Source
1. Clone this repo into your ROS2 workspace
2. Run `rosdep install --from-paths src -y --ignore-src` to install dependencies
3. Run `colcon build`
4. Your usual ROS2 routines: `source install/setup.zsh`, etc.

## Usage

#### Launch Default Configuration from Command Line
Run the following command,
```bash
ros2 launch vrpn_mocap client.launch.yaml server:=<server ip> port:=<port>
```
replacing `<server ip>` and `<port>` with your VRPN server ip and port, e.g.
```bash
ros2 launch vrpn_mocap client.launch.yaml server:=192.168.0.4 port:=3883
```
Then with `ros2 topic list`, you should be able to see the following topics
```bash
/vrpn_mocap/<tracker_name>/pose
/vrpn_mocap/<tracker_name>/twist # optional when mocap reports velocity data
/vrpn_mocap/<tracker_name>/accel # optional when mocap reports acceleration data
```
where `<tracker_name>` is usually the name of your tracked objects.

#### Customized Launch
Check out the default [parameter file](config/client.yaml) and
[launch file](launch/client.launch.yaml). You can then write your own launch
file with custom configurations.

#### Bounded pose-only containment

The default tracker/message selection remains compatible with upstream: an
empty allowlist discovers every non-blacklisted tracker and all three message
types are enabled. The documented sensor-index bound and RSS watchdog are new
safety behavior. For a deliberately restricted client, use:

```bash
ros2 launch vrpn_mocap client_containment.launch.yaml server:=<server ip> port:=3883
```

The containment configuration creates only `g1_body` and `g1_pelvis_calib`,
registers only the pose user callback, rejects sensor indices above 64 before
any base-managed VRPN pose/twist/accel wire decoder, records rate-limited
process/lifecycle diagnostics, warns at 512 MiB RSS, and requests a normal
shutdown at 1 GiB RSS.

The launch file alone does not apply the process-level `RLIMIT_AS` backstop and
is not the bounded soak procedure. Use `scripts/bounded_soak.py` for diagnostic
runs that must remain below 1 GiB; its fixed endpoint/config/executable checks,
non-relaxable 128 MiB external RSS backstop, 900-second active limit, and
bounded cleanup are documented below.

#### Parameters
- `server (string)` -- server name, either ip address or domain name (default: `"localhost"`)
- `port (int)` -- VRPN server port (default: `3883`)
- `frame_id (string)` -- frame name of the fixed world frame (default: `"world"`)
- `update_freq (double)` -- frequency of the motion capture data publisher (default: `100.`)
- `refresh_freq (double)` -- frequency of dynamic adding new tracked objects (default: `1.`)
- `sensor_data_qos` -- use best effort QoS for VRPN data stream, set to false to use
  system default QoS which is reliable (default: `true`)
- `multi_sensor (bool)` -- set to true if there are more than one sensor (frame) reporting on
  the same object (default: `false`)
- `use_vrpn_timestamps (bool)` -- use timestamps coming from VRPN. This ensures that the interval between frames timestamps is not modified (default: `false`)
- `tracker_allowlist (string array)` -- raw VRPN sender names allowed to create a tracker;
  an empty array preserves discovery of every non-blacklisted sender (default: `[]`)
- `publish_pose`, `publish_twist`, `publish_accel (bool)` -- register and publish each
  user message callback (defaults: all `true`)
- `max_sensor_index (int)` -- inclusive sensor index bound applied before both the
  ROS publisher vector and VRPN remote callback array can grow (default: `64`, hard maximum: `4096`)
- `diagnostic_logging (bool)` -- enable rate-limited lifecycle/process diagnostics (default: `false`)
- `diagnostic_interval_sec (double)` -- process diagnostic and watchdog interval (default: `5.0`)
- `rss_watchdog_enabled (bool)` -- enable the RSS watchdog (default: `true`)
- `rss_warning_mib`, `rss_shutdown_mib (int)` -- one-shot warning and normal shutdown
  thresholds (defaults: `512`, `1024`)

The read-only, exact-PID RMW soak procedure and the known VRPN 7.35 constraint
are documented in [docs/VRPN_ML1.md](docs/VRPN_ML1.md).

### Acknowledgement
Some ideas are borrowed from the well known
[vrpn\_client\_ros](https://github.com/ros-drivers/vrpn_client_ros) -- a ROS1
package for interfacing with VRPN devices. I thank the authors and developers
for delivering and maintaining the original implementation.
