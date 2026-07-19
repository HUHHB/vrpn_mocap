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

"""Offline safety tests for the bounded soak supervisor."""

import contextlib
import fcntl
import functools
import importlib.util
import io
import os
import pathlib
import subprocess
import sys
import tempfile
import time
import unittest
from unittest import mock


if len(sys.argv) > 1:
    SOURCE_ROOT = pathlib.Path(sys.argv.pop(1)).resolve()
else:
    SOURCE_ROOT = pathlib.Path(__file__).resolve().parents[1]

SPEC = importlib.util.spec_from_file_location(
    "bounded_soak_under_test", SOURCE_ROOT / "scripts" / "bounded_soak.py"
)
assert SPEC is not None and SPEC.loader is not None
SOAK = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = SOAK
SPEC.loader.exec_module(SOAK)


class RuntimePathTests(unittest.TestCase):
    def test_external_rss_backstop_cannot_be_relaxed_above_128_mib(self):
        default_args = SOAK.parse_args(
            ["--rmw", "default", "--acknowledge-read-only-vrpn"]
        )
        self.assertEqual(128, default_args.backstop_rss_mib)
        self.assertEqual(128, SOAK.MAX_BACKSTOP_RSS_MIB)

        with tempfile.TemporaryDirectory(
            prefix="vrpn_ml2_backstop_", dir="/tmp"
        ) as temp:
            executable = pathlib.Path(temp) / "client_node"
            executable.write_text("#!/bin/sh\nexit 0\n", encoding="utf-8")
            executable.chmod(0o755)
            paths = SOAK.RuntimePaths(
                source_root=SOURCE_ROOT,
                workspace=pathlib.Path(temp),
                executable=executable,
                params_file=SOURCE_ROOT / "config" / "client_containment.yaml",
            )
            SOAK.validate_args(default_args, paths)

        for relaxed_limit in (129, 896):
            with self.subTest(relaxed_limit=relaxed_limit):
                args = SOAK.parse_args(
                    [
                        "--rmw",
                        "default",
                        "--backstop-rss-mib",
                        str(relaxed_limit),
                        "--acknowledge-read-only-vrpn",
                    ]
                )
                with self.assertRaisesRegex(ValueError, "<=128 MiB"):
                    SOAK.validate_args(args)

    def test_source_and_installed_locations_resolve_same_workspace(self):
        source_paths = SOAK.discover_runtime_paths(
            SOURCE_ROOT / "scripts" / "bounded_soak.py"
        )
        expected_workspace = SOURCE_ROOT.parents[1]
        self.assertEqual(SOURCE_ROOT, source_paths.source_root)
        self.assertEqual(expected_workspace, source_paths.workspace)
        self.assertEqual(
            expected_workspace
            / "install"
            / "vrpn_mocap"
            / "lib"
            / "vrpn_mocap"
            / "client_node",
            source_paths.executable,
        )

        installed_script = (
            expected_workspace
            / "install"
            / "vrpn_mocap"
            / "lib"
            / "vrpn_mocap"
            / "bounded_soak.py"
        )
        installed_paths = SOAK.discover_runtime_paths(installed_script)
        self.assertEqual(source_paths, installed_paths)

    def test_cli_cannot_override_executable_or_parameter_file(self):
        for forbidden in (
            "--executable",
            "--params-file",
            "--server",
            "--port",
        ):
            with self.subTest(forbidden=forbidden):
                with contextlib.redirect_stderr(io.StringIO()):
                    with self.assertRaises(SystemExit):
                        SOAK.parse_args(
                            ["--rmw", "default", forbidden, "/tmp/not-a-client"]
                        )


class ContainmentParameterTests(unittest.TestCase):
    def setUp(self):
        self.original = (
            SOURCE_ROOT / "config" / "client_containment.yaml"
        ).read_text(encoding="utf-8")

    def validate_mutation(self, old: str, new: str):
        self.assertIn(old, self.original)
        with tempfile.TemporaryDirectory(prefix="vrpn_ml1_params_", dir="/tmp") as temp:
            path = pathlib.Path(temp) / "params.yaml"
            path.write_text(self.original.replace(old, new), encoding="utf-8")
            with self.assertRaises(ValueError):
                SOAK.validate_containment_parameters(path)

    def test_repository_containment_file_passes_exact_semantics(self):
        SOAK.validate_containment_parameters(
            SOURCE_ROOT / "config" / "client_containment.yaml"
        )

    def test_allowlist_message_flags_watchdog_and_cap_fail_closed(self):
        mutations = (
            ("      - g1_pelvis_calib\n", ""),
            ("    publish_twist: false", "    publish_twist: true"),
            ("    publish_accel: false", "    publish_accel: true"),
            ("    rss_watchdog_enabled: true", "    rss_watchdog_enabled: false"),
            ("    rss_shutdown_mib: 1024", "    rss_shutdown_mib: 2048"),
            ("    max_sensor_index: 64", "    max_sensor_index: 65"),
            ("    diagnostic_interval_sec: 5.0", "    diagnostic_interval_sec: 5"),
        )
        for old, new in mutations:
            with self.subTest(old=old, new=new):
                self.validate_mutation(old, new)

    def test_server_or_port_in_parameter_file_is_rejected(self):
        self.validate_mutation(
            "  ros__parameters:\n", "  ros__parameters:\n    server: localhost\n"
        )


class RmwAndProcessIdentityTests(unittest.TestCase):
    def test_cli_accepts_only_the_three_audited_rmw_modes(self):
        for mode in ("default", "fastrtps", "cyclone"):
            with self.subTest(mode=mode):
                args = SOAK.parse_args(["--rmw", mode])
                self.assertEqual(mode, args.rmw)
        with contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                SOAK.parse_args(["--rmw", "unreviewed"])

    def test_output_root_requires_an_absolute_non_root_path(self):
        paths = SOAK.RUNTIME_PATHS
        for invalid in (pathlib.Path("relative"), pathlib.Path("/")):
            with self.subTest(path=str(invalid)):
                args = SOAK.parse_args(
                    [
                        "--rmw",
                        "fastrtps",
                        "--acknowledge-read-only-vrpn",
                        "--output-root",
                        str(invalid),
                    ]
                )
                with self.assertRaisesRegex(ValueError, "output root"):
                    SOAK.validate_args(args, paths)

    def test_output_root_accepts_an_absolute_session_path(self):
        paths = SOAK.RUNTIME_PATHS
        args = SOAK.parse_args(
            [
                "--rmw",
                "fastrtps",
                "--acknowledge-read-only-vrpn",
                "--output-root",
                "/tmp/vrpn-supervisor-test-output",
            ]
        )
        with mock.patch.object(SOAK, "find_matching_executable_pids", return_value=[]):
            SOAK.validate_args(args, paths)

    def test_default_accepts_actual_single_concrete_rmw(self):
        libraries = ["librmw_cyclonedds_cpp.so"]
        self.assertEqual(libraries, SOAK.validate_loaded_rmw(libraries, None))

    def test_multiple_or_wrong_fixed_rmw_is_rejected(self):
        with self.assertRaises(RuntimeError):
            SOAK.validate_loaded_rmw(
                ["librmw_cyclonedds_cpp.so", "librmw_fastrtps_cpp.so"], None
            )
        with self.assertRaises(RuntimeError):
            SOAK.validate_loaded_rmw(
                ["librmw_fastrtps_cpp.so"], "librmw_cyclonedds_cpp.so"
            )

    def test_proc_reads_are_bound_to_pid_starttime(self):
        starttime = SOAK.read_starttime(os.getpid())
        sample = SOAK.sample_process(os.getpid(), starttime, 0.0)
        self.assertEqual(os.getpid(), sample["pid"])
        self.assertGreater(sample["rss_kib"], 0)
        with self.assertRaises(RuntimeError):
            SOAK.verify_process_identity(os.getpid(), "not-the-starttime")

    def test_existing_exact_executable_is_discovered(self):
        matches = SOAK.find_matching_executable_pids(pathlib.Path("/proc/self/exe"))
        self.assertIn(os.getpid(), matches)


class DeadlineAndInheritanceTests(unittest.TestCase):
    def test_deadline_sample_requires_a_live_identity_bound_process(self):
        class CurrentProcess:
            pid = os.getpid()

            @staticmethod
            def poll():
                return None

        class ExitedProcess:
            pid = os.getpid()

            @staticmethod
            def poll():
                return 0

        starttime = SOAK.read_starttime(os.getpid())
        terminal = SOAK.sample_process_at_deadline(CurrentProcess(), starttime, 900.0)
        self.assertIsNotNone(terminal)
        assert terminal is not None
        self.assertEqual(os.getpid(), terminal["pid"])
        self.assertEqual(900.0, terminal["elapsed_sec"])
        self.assertIsNone(
            SOAK.sample_process_at_deadline(ExitedProcess(), starttime, 900.0)
        )

    def test_stop_escalation_kills_ignoring_child_before_hard_deadline(self):
        child = subprocess.Popen(
            [
                sys.executable,
                "-c",
                (
                    "import signal,time;"
                    "signal.signal(signal.SIGINT,signal.SIG_IGN);"
                    "signal.signal(signal.SIGTERM,signal.SIG_IGN);"
                    "print('ready',flush=True);time.sleep(60)"
                ),
            ],
            stdout=subprocess.PIPE,
            text=True,
        )
        assert child.stdout is not None
        self.assertEqual("ready", child.stdout.readline().strip())
        starttime = SOAK.read_starttime(child.pid)
        hard_deadline = time.monotonic() + 0.35
        return_code = SOAK.stop_exact_process(child, starttime, hard_deadline)
        child.stdout.close()
        self.assertLess(return_code, 0)
        self.assertLessEqual(time.monotonic(), hard_deadline + 0.15)

    def test_preexec_keeps_lock_and_pdeathsig_across_exec(self):
        lock_file = tempfile.NamedTemporaryFile(
            prefix="vrpn_ml1_lock_", dir="/tmp", delete=False
        )
        lock_path = pathlib.Path(lock_file.name)
        child = None
        try:
            lock_fd = lock_file.fileno()
            fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            parent_pid = os.getpid()
            child = subprocess.Popen(
                [
                    sys.executable,
                    "-c",
                    (
                        "import ctypes,os,sys,time;"
                        "os.fstat(int(sys.argv[1]));"
                        "value=ctypes.c_int();libc=ctypes.CDLL(None);"
                        "assert libc.prctl(2,ctypes.byref(value),0,0,0)==0;"
                        "print('ready:'+str(value.value),flush=True);time.sleep(0.5)"
                    ),
                    str(lock_fd),
                ],
                stdout=subprocess.PIPE,
                text=True,
                close_fds=True,
                pass_fds=(lock_fd,),
                preexec_fn=functools.partial(
                    SOAK.child_setup, 512 * 1024 * 1024, parent_pid
                ),
            )
            assert child.stdout is not None
            self.assertEqual(
                "ready:{}".format(SOAK.signal.SIGTERM),
                child.stdout.readline().strip(),
            )
            lock_file.close()
            with lock_path.open("w") as contender:
                with self.assertRaises(BlockingIOError):
                    fcntl.flock(contender.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            self.assertEqual(0, child.wait(timeout=5.0))
            child.stdout.close()
            with lock_path.open("w") as contender:
                fcntl.flock(contender.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        finally:
            if child is not None and child.poll() is None:
                child.kill()
                child.wait(timeout=5.0)
            lock_file.close()
            lock_path.unlink(missing_ok=True)


if __name__ == "__main__":
    unittest.main()
