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
"""Run one bounded, read-only vrpn_mocap client soak and sample exact-PID /proc data."""

import argparse
import ctypes
import csv
import datetime as dt
import fcntl
import functools
import hashlib
import json
import os
import pathlib
import re
import resource
import signal
import subprocess
import sys
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, TextIO


ALLOWED_SERVER = "10.1.1.100"
ALLOWED_PORT = 3883
PACKAGE_NAME = "vrpn_mocap"
CONTAINMENT_NODE_KEY = "/vrpn_mocap/vrpn_mocap_client_node"
EXPECTED_ALLOWLIST = ["g1_body", "g1_pelvis_calib"]
EXPECTED_CONTAINMENT_PARAMETERS = {
    "frame_id": "world",
    "update_freq": 100.0,
    "refresh_freq": 1.0,
    "multi_sensor": False,
    "sensor_data_qos": True,
    "use_vrpn_timestamps": False,
    "tracker_allowlist": EXPECTED_ALLOWLIST,
    "publish_pose": True,
    "publish_twist": False,
    "publish_accel": False,
    "max_sensor_index": 64,
    "diagnostic_logging": True,
    "diagnostic_interval_sec": 5.0,
    "rss_watchdog_enabled": True,
    "rss_warning_mib": 512,
    "rss_shutdown_mib": 1024,
}
MAX_DURATION_SEC = 15 * 60
SAMPLE_INTERVAL_SEC = 5.0
WATCHDOG_POLL_SEC = 0.1
CLEANUP_GRACE_SEC = 2.0
SIGINT_GRACE_SEC = 1.25
SIGTERM_GRACE_SEC = 0.5
MAX_AS_LIMIT_MIB = 960
MAX_BACKSTOP_RSS_MIB = 128
LOCK_PATH = pathlib.Path("/tmp/vrpn_mocap_bounded_soak.lock")
OUTPUT_ROOT = pathlib.Path("/tmp/vrpn_ml1_soak")
CONCRETE_RMW_PATTERN = re.compile(
    r"/(librmw_(?:fastrtps_cpp|cyclonedds_cpp|connext_cpp)\.so(?:\.\d+)*)"
)
PR_SET_PDEATHSIG = 1
LIBC = ctypes.CDLL(None, use_errno=True)


@dataclass(frozen=True)
class RuntimePaths:
    source_root: pathlib.Path
    workspace: pathlib.Path
    executable: pathlib.Path
    params_file: pathlib.Path


def discover_runtime_paths(script_path: pathlib.Path) -> RuntimePaths:
    """Locate the fixed source/config and install executable in this workspace."""
    absolute_script = script_path.absolute()
    if absolute_script.parent.name == "scripts":
        source_root = absolute_script.parent.parent.resolve()
        workspace = source_root.parents[1]
    else:
        install_root = next(
            (parent for parent in absolute_script.parents if parent.name == "install"),
            None,
        )
        if install_root is None:
            raise RuntimeError("cannot locate workspace from bounded_soak.py")
        workspace = install_root.parent.resolve()
        source_root = workspace / "src" / PACKAGE_NAME
    return RuntimePaths(
        source_root=source_root,
        workspace=workspace,
        executable=(
            workspace
            / "install"
            / PACKAGE_NAME
            / "lib"
            / PACKAGE_NAME
            / "client_node"
        ),
        params_file=source_root / "config" / "client_containment.yaml",
    )


RUNTIME_PATHS = discover_runtime_paths(pathlib.Path(__file__))


def parse_args(argv: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--rmw", required=True, choices=("default", "fastrtps", "cyclone")
    )
    parser.add_argument("--duration-sec", type=int, default=MAX_DURATION_SEC)
    parser.add_argument("--ros-domain-id", type=int)
    parser.add_argument("--as-limit-mib", type=int, default=MAX_AS_LIMIT_MIB)
    parser.add_argument(
        "--backstop-rss-mib", type=int, default=MAX_BACKSTOP_RSS_MIB
    )
    parser.add_argument(
        "--output-root",
        type=pathlib.Path,
        default=OUTPUT_ROOT,
        help="root for the unique durable supervisor evidence directory",
    )
    parser.add_argument(
        "--acknowledge-read-only-vrpn",
        action="store_true",
        help="Required acknowledgement: this starts only the read-only VRPN client.",
    )
    return parser.parse_args(argv)


def load_containment_parameters(params_file: pathlib.Path) -> Dict[str, object]:
    try:
        import yaml
    except ImportError as error:
        raise ValueError("PyYAML is required to validate containment parameters") from error
    try:
        document = yaml.safe_load(params_file.read_text(encoding="utf-8"))
    except (OSError, yaml.YAMLError) as error:
        raise ValueError("cannot parse containment parameter file: {}".format(error)) from error
    if not isinstance(document, dict) or set(document) != {CONTAINMENT_NODE_KEY}:
        raise ValueError("containment file must contain exactly the audited client node")
    node = document[CONTAINMENT_NODE_KEY]
    if not isinstance(node, dict) or set(node) != {"ros__parameters"}:
        raise ValueError("containment node must contain exactly ros__parameters")
    parameters = node["ros__parameters"]
    if not isinstance(parameters, dict):
        raise ValueError("containment ros__parameters must be a mapping")
    return parameters


def validate_containment_parameters(params_file: pathlib.Path) -> None:
    parameters = load_containment_parameters(params_file)
    if set(parameters) != set(EXPECTED_CONTAINMENT_PARAMETERS):
        raise ValueError(
            "containment parameter keys differ from the audited exact schema"
        )
    for key, expected in EXPECTED_CONTAINMENT_PARAMETERS.items():
        if (
            key not in parameters
            or type(parameters[key]) is not type(expected)
            or parameters[key] != expected
        ):
            raise ValueError(
                "containment parameter {} must equal {!r}".format(key, expected)
            )


def find_matching_executable_pids(executable: pathlib.Path) -> List[int]:
    target = str(executable.resolve())
    matches: List[int] = []
    for entry in pathlib.Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            loaded_link = os.readlink(str(entry / "exe"))
        except (FileNotFoundError, PermissionError, ProcessLookupError, OSError):
            continue
        if loaded_link.endswith(" (deleted)"):
            loaded_link = loaded_link[:-len(" (deleted)")]
        loaded_executable = os.path.realpath(loaded_link)
        if loaded_executable == target:
            matches.append(int(entry.name))
    return sorted(matches)


def validate_args(args: argparse.Namespace, paths: RuntimePaths = RUNTIME_PATHS) -> None:
    if not args.acknowledge_read_only_vrpn:
        raise ValueError("--acknowledge-read-only-vrpn is required")
    if args.duration_sec <= 0 or args.duration_sec > MAX_DURATION_SEC:
        raise ValueError("duration must be in the range 1..900 seconds")
    if args.ros_domain_id is not None and not 0 <= args.ros_domain_id <= 232:
        raise ValueError("ROS domain ID must be in the range 0..232")
    if args.as_limit_mib <= 0 or args.as_limit_mib > MAX_AS_LIMIT_MIB:
        raise ValueError("address-space hard limit must be in the range 1..960 MiB")
    if (
        args.backstop_rss_mib <= 0
        or args.backstop_rss_mib > MAX_BACKSTOP_RSS_MIB
        or args.backstop_rss_mib >= args.as_limit_mib
    ):
        raise ValueError(
            "RSS backstop must be positive, <={} MiB, and below AS limit".format(
                MAX_BACKSTOP_RSS_MIB
            )
        )
    output_root = args.output_root.expanduser()
    if not output_root.is_absolute() or output_root == pathlib.Path("/"):
        raise ValueError("output root must be an absolute, non-root path")
    if not paths.executable.is_file() or not os.access(paths.executable, os.X_OK):
        raise ValueError(
            "client executable is missing or not executable: {}".format(
                paths.executable
            )
        )
    if not paths.params_file.is_file():
        raise ValueError("containment parameter file is missing: {}".format(paths.params_file))
    validate_containment_parameters(paths.params_file)
    existing_pids = find_matching_executable_pids(paths.executable)
    if existing_pids:
        raise ValueError(
            "refusing to overlap existing workspace client PID(s): {}".format(
                ",".join(str(pid) for pid in existing_pids)
            )
        )


def child_setup(as_limit_bytes: int, expected_parent_pid: int) -> None:
    signal.signal(signal.SIGTERM, signal.SIG_DFL)
    resource.setrlimit(resource.RLIMIT_AS, (as_limit_bytes, as_limit_bytes))
    if LIBC.prctl(PR_SET_PDEATHSIG, signal.SIGTERM, 0, 0, 0) != 0:
        error_number = ctypes.get_errno()
        raise OSError(error_number, os.strerror(error_number))
    # Close the fork-before-prctl race: if the supervisor already died, terminate now.
    if os.getppid() != expected_parent_pid:
        os.kill(os.getpid(), signal.SIGTERM)
        os._exit(128 + signal.SIGTERM)


def read_text(path: pathlib.Path) -> str:
    return path.read_text(encoding="utf-8", errors="replace")


def read_starttime(pid: int) -> str:
    stat_text = read_text(pathlib.Path("/proc") / str(pid) / "stat")
    closing_parenthesis = stat_text.rfind(")")
    if closing_parenthesis < 0:
        raise RuntimeError("unexpected /proc/{}/stat format".format(pid))
    # The tail begins at field 3 (state), so zero-based tail[19] is field 22.
    fields = stat_text[closing_parenthesis + 1:].split()
    if len(fields) <= 19:
        raise RuntimeError("unexpected /proc/{}/stat format".format(pid))
    return fields[19]


def verify_process_identity(pid: int, expected_starttime: str) -> None:
    if read_starttime(pid) != expected_starttime:
        raise RuntimeError("exact client PID starttime changed")


def parse_proc_fields(text: str) -> Dict[str, int]:
    result: Dict[str, int] = {}
    for line in text.splitlines():
        if ":" not in line:
            continue
        key, value = line.split(":", 1)
        match = re.search(r"-?\d+", value)
        if match:
            result[key] = int(match.group(0))
    return result


def count_entries(path: pathlib.Path) -> int:
    return sum(1 for name in path.iterdir() if name.name not in (".", ".."))


def sample_process(pid: int, expected_starttime: str, elapsed: float) -> Dict[str, object]:
    proc = pathlib.Path("/proc") / str(pid)
    verify_process_identity(pid, expected_starttime)
    smaps = parse_proc_fields(read_text(proc / "smaps_rollup"))
    status = parse_proc_fields(read_text(proc / "status"))
    result = {
        "wall_time": dt.datetime.now(dt.timezone.utc).isoformat(),
        "elapsed_sec": round(elapsed, 3),
        "pid": pid,
        "starttime": expected_starttime,
        "rss_kib": smaps.get("Rss", status.get("VmRSS", 0)),
        "anonymous_kib": smaps.get("Anonymous", 0),
        "private_dirty_kib": smaps.get("Private_Dirty", 0),
        "vmrss_kib": status.get("VmRSS", 0),
        "vmsize_kib": status.get("VmSize", 0),
        "rssanon_kib": status.get("RssAnon", 0),
        "status_threads": status.get("Threads", 0),
        "task_count": count_entries(proc / "task"),
        "fd_count": count_entries(proc / "fd"),
    }
    verify_process_identity(pid, expected_starttime)
    return result


def sample_process_at_deadline(
    process: subprocess.Popen, expected_starttime: str, elapsed: float
) -> Optional[Dict[str, object]]:
    """Return an identity-bound terminal sample only if the client is still alive."""
    if process.poll() is not None:
        return None
    return sample_process(process.pid, expected_starttime, elapsed)


def loaded_concrete_rmw(pid: int, expected_starttime: str) -> List[str]:
    verify_process_identity(pid, expected_starttime)
    maps = read_text(pathlib.Path("/proc") / str(pid) / "maps")
    libraries = sorted(set(CONCRETE_RMW_PATTERN.findall(maps)))
    verify_process_identity(pid, expected_starttime)
    return libraries


def validate_loaded_rmw(libraries: List[str], expected: Optional[str]) -> List[str]:
    if len(libraries) != 1:
        raise RuntimeError("expected exactly one concrete RMW, loaded {}".format(libraries))
    if expected is not None and libraries[0] != expected:
        raise RuntimeError(
            "unexpected concrete RMW: expected {}, loaded {}".format(expected, libraries)
        )
    return libraries


def verify_rmw(
    process: subprocess.Popen,
    expected_starttime: str,
    expected: Optional[str],
    hard_deadline: float,
) -> List[str]:
    deadline = min(time.monotonic() + 10.0, hard_deadline)
    while time.monotonic() < deadline:
        if process.poll() is not None:
            raise RuntimeError("client exited before RMW verification")
        libraries = loaded_concrete_rmw(process.pid, expected_starttime)
        if libraries:
            return validate_loaded_rmw(libraries, expected)
        time.sleep(WATCHDOG_POLL_SEC)
    raise RuntimeError("timed out waiting for concrete RMW shared library")


def stop_exact_process(
    process: subprocess.Popen, expected_starttime: Optional[str], cleanup_deadline: float
) -> int:
    return_code = process.poll()
    if return_code is not None:
        return return_code
    if expected_starttime is not None:
        verify_process_identity(process.pid, expected_starttime)

    def wait_bounded(maximum_seconds: float) -> Optional[int]:
        remaining = min(maximum_seconds, max(0.0, cleanup_deadline - time.monotonic()))
        if remaining <= 0.0:
            return process.poll()
        try:
            return process.wait(timeout=remaining)
        except subprocess.TimeoutExpired:
            return None

    process.send_signal(signal.SIGINT)
    return_code = wait_bounded(SIGINT_GRACE_SEC)
    if return_code is not None:
        return return_code
    process.terminate()
    return_code = wait_bounded(SIGTERM_GRACE_SEC)
    if return_code is not None:
        return return_code
    process.kill()
    try:
        # SIGKILL bounds the child lifetime even if reaping crosses the deadline.
        return process.wait(timeout=max(0.1, cleanup_deadline - time.monotonic()))
    except subprocess.TimeoutExpired:
        raise RuntimeError("failed to reap client after SIGKILL")


def sha256_file(path: pathlib.Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def run(
    args: argparse.Namespace,
    lock_file: TextIO,
    paths: RuntimePaths = RUNTIME_PATHS,
) -> int:
    lock_fd = lock_file.fileno()
    stamp = dt.datetime.now().strftime("%Y%m%dT%H%M%S")
    output_root = args.output_root.expanduser().resolve()
    output_root.mkdir(parents=True, exist_ok=True)
    output = output_root / "{}_{}".format(stamp, args.rmw)
    output.mkdir(parents=True, exist_ok=False)
    stdout_path = output / "client.log"
    csv_path = output / "samples.csv"
    metadata_path = output / "metadata.json"

    environment = os.environ.copy()
    environment.pop("CYCLONEDDS_URI", None)
    if args.ros_domain_id is not None:
        environment["ROS_DOMAIN_ID"] = str(args.ros_domain_id)
    if args.rmw == "default":
        environment.pop("RMW_IMPLEMENTATION", None)
        expected_rmw = None
    elif args.rmw == "fastrtps":
        environment["RMW_IMPLEMENTATION"] = "rmw_fastrtps_cpp"
        expected_rmw = "librmw_fastrtps_cpp.so"
    else:
        environment["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
        expected_rmw = "librmw_cyclonedds_cpp.so"

    command = [
        str(paths.executable),
        "--ros-args",
        "--params-file",
        str(paths.params_file),
        "-r",
        "__ns:=/vrpn_mocap",
        "-r",
        "__node:=vrpn_mocap_client_node",
        "-p",
        "server:={}".format(ALLOWED_SERVER),
        "-p",
        "port:={}".format(ALLOWED_PORT),
    ]
    metadata: Dict[str, object] = {
        "mode": args.rmw,
        "ros_domain_id": environment.get("ROS_DOMAIN_ID"),
        "expected_vrpn_endpoint": "{}:{}".format(ALLOWED_SERVER, ALLOWED_PORT),
        "command": command,
        "executable_sha256": sha256_file(paths.executable.resolve()),
        "params_sha256": sha256_file(paths.params_file),
        "duration_limit_sec": args.duration_sec,
        "cleanup_grace_sec": CLEANUP_GRACE_SEC,
        "sample_interval_sec": SAMPLE_INTERVAL_SEC,
        "watchdog_poll_sec": WATCHDOG_POLL_SEC,
        "as_limit_mib": args.as_limit_mib,
        "backstop_rss_mib": args.backstop_rss_mib,
        "output_root": str(output_root),
        "cyclonedds_uri_present_in_child": "CYCLONEDDS_URI" in environment,
        "single_instance_enforcement": (
            "nonblocking flock inherited by child plus pre-spawn /proc executable scan"
        ),
        "completed": False,
    }
    process: Optional[subprocess.Popen] = None
    starttime: Optional[str] = None
    stop_reason = "startup_failure"
    return_code = 1
    max_rss_kib = 0
    launch_started: Optional[float] = None
    active_deadline: Optional[float] = None
    cleanup_deadline: Optional[float] = None

    try:
        with stdout_path.open("w", encoding="utf-8") as client_log:
            parent_pid = os.getpid()
            preexec_fn = functools.partial(
                child_setup, args.as_limit_mib * 1024 * 1024, parent_pid
            )
            launch_started = time.monotonic()
            active_deadline = launch_started + args.duration_sec
            cleanup_deadline = active_deadline + CLEANUP_GRACE_SEC
            process = subprocess.Popen(
                command,
                env=environment,
                stdin=subprocess.DEVNULL,
                stdout=client_log,
                stderr=subprocess.STDOUT,
                close_fds=True,
                pass_fds=(lock_fd,),
                preexec_fn=preexec_fn,
            )
            starttime = read_starttime(process.pid)
            metadata["pid"] = process.pid
            metadata["starttime"] = starttime
            metadata["exe"] = os.readlink("/proc/{}/exe".format(process.pid))
            metadata["cmdline"] = read_text(
                pathlib.Path("/proc") / str(process.pid) / "cmdline"
            ).replace("\x00", " ").strip()
            verify_process_identity(process.pid, starttime)
            metadata["loaded_rmw"] = verify_rmw(
                process, starttime, expected_rmw, active_deadline
            )

            fieldnames = [
                "wall_time",
                "elapsed_sec",
                "pid",
                "starttime",
                "rss_kib",
                "anonymous_kib",
                "private_dirty_kib",
                "vmrss_kib",
                "vmsize_kib",
                "rssanon_kib",
                "status_threads",
                "task_count",
                "fd_count",
            ]
            with csv_path.open("w", encoding="utf-8", newline="") as sample_file:
                writer = csv.DictWriter(sample_file, fieldnames=fieldnames)
                writer.writeheader()
                started = launch_started
                next_sample = started
                while time.monotonic() < active_deadline:
                    if process.poll() is not None:
                        stop_reason = "client_exited_early"
                        break
                    now = time.monotonic()
                    metrics = sample_process(process.pid, starttime, now - started)
                    rss_kib = int(metrics["rss_kib"])
                    max_rss_kib = max(max_rss_kib, rss_kib)
                    if rss_kib >= args.backstop_rss_mib * 1024:
                        stop_reason = "external_rss_backstop"
                        break
                    if now >= next_sample:
                        writer.writerow(metrics)
                        sample_file.flush()
                        while next_sample <= now:
                            next_sample += SAMPLE_INTERVAL_SEC
                    time.sleep(WATCHDOG_POLL_SEC)
                else:
                    terminal_metrics = sample_process_at_deadline(
                        process, starttime, time.monotonic() - started
                    )
                    if terminal_metrics is None:
                        stop_reason = "client_exited_early"
                    else:
                        rss_kib = int(terminal_metrics["rss_kib"])
                        max_rss_kib = max(max_rss_kib, rss_kib)
                        if rss_kib >= args.backstop_rss_mib * 1024:
                            stop_reason = "external_rss_backstop"
                        else:
                            writer.writerow(terminal_metrics)
                            sample_file.flush()
                            stop_reason = "duration_complete"
            return_code = stop_exact_process(process, starttime, cleanup_deadline)
    except (OSError, RuntimeError, ValueError, subprocess.SubprocessError) as error:
        metadata["error"] = str(error)
        stop_reason = "supervisor_error"
    except KeyboardInterrupt:
        metadata["error"] = "supervisor interrupted"
        stop_reason = "supervisor_interrupted"
    finally:
        if process is not None and process.poll() is None:
            stop_deadline = min(
                cleanup_deadline
                if cleanup_deadline is not None
                else time.monotonic() + CLEANUP_GRACE_SEC,
                time.monotonic() + CLEANUP_GRACE_SEC,
            )
            try:
                return_code = stop_exact_process(process, starttime, stop_deadline)
            except (OSError, RuntimeError, subprocess.SubprocessError) as error:
                metadata.setdefault("stop_error", str(error))
                return_code = process.poll() if process.poll() is not None else -1
        if launch_started is not None:
            metadata["client_elapsed_sec"] = round(
                time.monotonic() - launch_started, 3
            )
        metadata["stop_reason"] = stop_reason
        metadata["client_return_code"] = return_code
        metadata["max_rss_kib"] = max_rss_kib
        metadata["completed"] = stop_reason == "duration_complete" and return_code == 0
        metadata_path.write_text(
            json.dumps(metadata, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
        print(str(output))

    return 0 if metadata["completed"] and return_code == 0 else 1


def main() -> int:
    args = parse_args()
    try:
        validate_args(args, RUNTIME_PATHS)
    except ValueError as error:
        print("error: {}".format(error), file=sys.stderr)
        return 2
    LOCK_PATH.parent.mkdir(parents=True, exist_ok=True)
    with LOCK_PATH.open("w", encoding="utf-8") as lock_file:
        try:
            fcntl.flock(lock_file.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print("error: another bounded soak is already running", file=sys.stderr)
            return 3
        return run(args, lock_file, RUNTIME_PATHS)


if __name__ == "__main__":
    sys.exit(main())
