# VRPN-ML1 bounded diagnostics

This branch is based on upstream commit
`700c5563fea60aafaf02a94a90af3a20553e2c12`. It is a read-only MoCap client
diagnostic. It contains no Unitree SDK/RPC calls, sends no robot command, and
must not be used to move a robot.

## Static lifecycle finding

The strongest source-level candidate for delayed GiB-scale anonymous RSS was an
unchecked signed `vrpn_int32 sensor` converted to `size_t` and passed to
`publisher_vector.resize(sensor + 1)`. Pose, velocity, and acceleration each had
an independent vector and all three user callbacks were registered by default.

VRPN 7.35 also maintains its own sensor-indexed callback array. Its concrete
pose/velocity/acceleration/unit-to-sensor handlers can grow that array after a
user callback returns. The local `BoundedTrackerRemote` therefore registers a
sender-specific `vrpn_ANY_TYPE` preflight. It decodes and validates the sensor
before VRPN dispatches a concrete handler. A payload below the preflight
minimum or an index outside `0..max_sensor_index` stops dispatch, records the
fault, and requests normal ROS shutdown. The loopback unit test checks that the
user callback is not called and VRPN's internal capacity does not grow.

VRPN's base remote remains the sole owner of every concrete wire handler and
its auto-delete record. The sender-specific preflight validates every
pose/velocity/acceleration/unit-to-sensor report before any concrete decoder;
containment registers only the pose user callback. This avoids both internal
sensor-array expansion and duplicate wire-handler unregistration at teardown.

This is a containment based on the installed VRPN 7.35 dispatcher ordering. It
does not prove that an anomalous sensor caused the historical OOM, nor does it
identify which upstream sender or transport condition could create one.

Tracker discovery now applies the allowlist before constructing a ROS node,
VRPN remote, callback, or publisher. A raw name already present in the map is not
constructed again. Successful callback registrations are paired with exactly
one unregister operation. Each Tracker retains the shared VRPN connection, and
the connection uses VRPN's required intrusive `removeReference()` cleanup.

## Safe RMW A/B soak

Run only one mode at a time, after the build and offline tests pass. The
supervisor has no CLI override for the workspace install `client_node`, source
containment file, `10.1.1.100:3883` endpoint, or `/tmp/vrpn_ml1_soak` output
root. It rejects any semantic drift from the exact two-name pose-only config,
records executable/config SHA-256 values, binds every `/proc` read to the exact
PID and starttime before and after the read, and verifies the loaded concrete
RMW from `/proc/<pid>/maps`. It samples every five seconds and never starts a ROS
logger process.

The 900-second active-soak limit begins immediately before `Popen`. At that
deadline the supervisor records one final identity-bound sample; the run is
complete only if the exact PID is still alive with the original starttime.
The supervisor then sends SIGINT; only bounded process teardown may follow,
with a two-second SIGINT/TERM/KILL cleanup deadline. Thus `client_elapsed_sec`
can be slightly above 900 seconds and must not be described as a process
lifetime strictly below 15 minutes. RSS is polled every 100 ms. The CLI default
and immutable maximum external threshold are both 128 MiB. A 960 MiB
`RLIMIT_AS` hard backstop is applied before ROS
initialization. The child
inherits the supervisor's nonblocking flock and uses Linux `PR_SET_PDEATHSIG`
plus a fork-parent race check, so a dead supervisor cannot silently release the
lock while leaving an unsupervised client. The hard backstop limits virtual
address space, not RSS, and is an emergency OOM guard rather than a leak fix.

The containment parameter file intentionally omits `server` and `port`; the
launch file or supervisor supplies them exactly once. This avoids a Foxy
constructor-time precedence trap observed when a file value of `localhost` and
a later CLI override were both present: the parameter service showed the CLI
value, but the already-created VRPN connection still used `localhost`.

System-default group (`RMW_IMPLEMENTATION` removed; exactly one concrete loaded
RMW is discovered and recorded rather than assumed):

```bash
python3 scripts/bounded_soak.py \
  --rmw default \
  --duration-sec 900 \
  --ros-domain-id 91 \
  --as-limit-mib 960 \
  --backstop-rss-mib 128 \
  --acknowledge-read-only-vrpn
```

After that exact process has exited and its output has been reviewed, run the
CycloneDDS group. The supervisor removes `CYCLONEDDS_URI` from the child:

```bash
python3 scripts/bounded_soak.py \
  --rmw cyclone \
  --duration-sec 900 \
  --ros-domain-id 91 \
  --as-limit-mib 960 \
  --backstop-rss-mib 128 \
  --acknowledge-read-only-vrpn
```

Domain 91 is the matched A/B isolation used below. On this host, CycloneDDS
0.7.11 crashes while processing discovery traffic on the inherited default
domain; omit this option only after that independent runtime issue is resolved.
For later daemon-isolated capture, use the audited `--rmw fastrtps` mode; it
sets `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` explicitly and verifies the loaded
concrete library from the exact client process.
Use `--output-root /absolute/session/path` when another bounded supervisor owns
the evidence session; the default remains `/tmp/vrpn_ml1_soak`. The child log,
samples, and metadata still live in one unique, exclusive subdirectory.

Each run writes `metadata.json`, `samples.csv`, and the client's stdout/stderr to
a unique directory below `/tmp/vrpn_ml1_soak`. A nonblocking lock prevents A and
B from overlapping, the child retains that lock if the supervisor dies, and a
pre-spawn `/proc/*/exe` snapshot rejects an already-running copy of the same
workspace binary. The snapshot cannot coordinate arbitrary external launchers
that race after it. The server is deliberately restricted to the read-only VRPN
endpoint `10.1.1.100:3883`.

## Evidence interpretation

A stable pose-only allowlist run establishes that this containment is usable for
that observation period. It does not by itself prove the historical root cause
or clear the unrestricted upstream configuration. If both 15-minute groups are
stable while the fault source remains unobserved, report
`CONTAINMENT_PASS_ROOT_CAUSE_OPEN`.

## 2026-07-19 diagnostic result

### Source review answers

1. The same raw sender name is not reconstructed by the single-threaded
   refresh path because the raw name is already a key in `trackers_`. The
   upstream map never removes entries, however, so an unbounded sequence of
   distinct names can accumulate objects.
2. Refresh does not replace or erase an existing Tracker and therefore does
   not itself orphan a callback. The new registry helper constructs before
   `emplace`, so a throwing factory cannot leave a null map entry.
3. Upstream Tracker destruction explicitly unregisters pose, twist, and accel
   user handlers. The new RAII guard pairs every successful registration with
   exactly one unregister, and shutdown logs showed both live objects return
   to zero. VRPN also auto-unregisters its internal remote handlers.
4. An upstream signed `vrpn_int32 sensor` could be converted to `size_t` and
   expand any of three publisher vectors without a bound. VRPN 7.35 can also
   expand its internal sensor callback array. The wrapper now rejects values
   outside `0..max_sensor_index` before conversion, and the remote preflight
   rejects them before the concrete VRPN handler runs.
5. Upstream registers pose, twist, and accel wire handlers by default. The
   final containment implementation retains only pose at the user-callback
   layer while its preflight bounds all sensor-bearing wire types. The final
   runtime runs measured two active pose user callbacks, two pose publishers,
   and zero twist/accel publishers.
6. A connection retry does not reconstruct an already mapped raw name, so it
   does not re-register its callback. New unique sender names remain the
   unrestricted-mode growth case; a non-empty allowlist closes that path.
7. ROS SensorDataQoS uses bounded KeepLast history and is not a strong
   explanation for 10--12 GiB by itself. Unbounded dynamic publisher creation
   and VRPN's internal remote array were plausible upstream paths. The bounded
   A/B runs show no publisher, FD, thread, or object accumulation, but do not
   prove which path caused the historical OOM.

The connection returned by `vrpn_get_connection_by_name` also requires
`removeReference()` rather than `delete`. Tracker now retains the shared
connection, callbacks are reset before the remote is destroyed, and Client
destroys its Tracker map before releasing the connection. This fixes a real
shutdown lifetime defect but is not the strongest explanation for delayed
growth.

### Bounded runtime evidence

The final runs used executable SHA-256
`10aceff9ab957119caafe6b7657a53a52f177dd5ca287ede7d67e9d7ef6daf57`
and containment-config SHA-256
`90a565faa768cf762149138e410a54b4d9ab412b80cdc4ba05a672c3c1e55a70`.
Both connected read-only to `10.1.1.100:3883` on ROS domain 91, used a
128 MiB external RSS trigger and 960 MiB `RLIMIT_AS`, and ran without a logger.
Every CSV includes the new exact-PID/starttime terminal sample after the
900-second deadline.

| Group | Exact PID / starttime | Runtime RMW from maps | Samples / terminal | RSS first / max / last (KiB) | Anonymous first / last (KiB) | Private_Dirty first / last (KiB) | FD range / threads |
| --- | --- | --- | --- | --- | --- | --- | --- |
| A, system-default environment | 145392 / 25504828 | `librmw_fastrtps_cpp.so` | 181 / 900.070 s | 21152 / 21660 / 21656 | 5400 / 5632 | 6032 / 6264 | 24--25 / 11 |
| B, CycloneDDS | 146354 / 25598890 | `librmw_cyclonedds_cpp.so` | 181 / 900.008 s | 10652 / 11056 / 11056 | 1856 / 2148 | 1856 / 2148 | 17--18 / 9 |

A completed in 900.078 seconds and B in 900.027 seconds including normal
teardown; both returned code 0 with `stop_reason=duration_complete`. The
system-default child had `RMW_IMPLEMENTATION` removed and actually loaded Fast
DDS. The B child loaded CycloneDDS and had no `CYCLONEDDS_URI`.

All 180 A diagnostics and all 179 B diagnostics reported
`vrpn_connected=1`, eight discovered senders, two allowed senders, and six
filtered senders. Each process constructed exactly the two allowlisted
Trackers, registered two pose callbacks, and created two pose sensor-0
publishers. Map/live/callback/publisher counts remained `2/2/2/2` throughout;
no twist or acceleration publisher was created. Shutdown destroyed both
Trackers, successfully unregistered one pose callback from each, and returned
the live count to zero. ML2 removes the former duplicate-unregistration path;
teardown must not emit `No such handler` for concrete wire handlers.

Neither run reported a sensor preflight fault, RSS warning/shutdown, connection
warning, or external backstop. Threads were constant. FD count had only the
listed one-descriptor transient and showed no persistent accumulation. A grew
504 KiB in total RSS and 232 KiB in anonymous/private-dirty memory; B grew
404 KiB in total RSS and 292 KiB in anonymous/private-dirty memory. These are
small startup/page-maintenance plateaus rather than the historical 10--12 GiB
shape. Both runs stayed connected and kept the two allowlisted pose publishers
active for the full sampled interval. Diagnostics are intentionally not
per-frame, so this does not claim that every individual frame was counted or
exclude a sub-five-second connection transient.

### Legacy and excluded-process disposition

Before final A/B, the requested final snapshot was taken for launch parent PID
102971 and client PID 102973. The parent had run for 2:42:24 with RSS 28128 KiB,
and the child had RSS 8592 KiB, Fast DDS, the default `client.yaml`, and loaded
`build/vrpn_mocap/client_node (deleted)`. Its invoked path was the workspace
install path, but the mapped executable was that old deleted image. It is
therefore excluded from final A/B evidence.

The tool sent one SIGINT only to parent PID 102971. A later audit of the
authoritative ROS launch log showed that launch forwarded SIGINT to child PID
102973 and, after its five-second grace expired, sent SIGTERM; no tool command
directly targeted the child and no SIGKILL was sent. The initial snapshot's
`escalation_signals: none` line was incomplete and is superseded by the
authoritative launch log for the child's signal history.

Additional default-config launch processes were also excluded. PID 139049
exited before any authorized signal was sent. After separate explicit
authorization, one SIGINT was sent to replacement launch parent PID 143103;
its launch log records forwarded SIGINT and SIGTERM to child PID 143105. The
bounded health probe and final A/B began only after the exact workspace-client
scan was clear.

CycloneDDS 0.7.11 could not run on the inherited default domain: both the local
fork and `/opt/ros/foxy` upstream client exited with SIGSEGV near 10.8 MiB RSS.
A GDB batch trace placed the fault in `libddsc.so.0`'s `dq.builtins` thread at
`ddsi_plist_init_frommsg` / `builtins_dqueue_handler`, while the main thread was
still in the initial VRPN handshake. Removing `RLIMIT_AS` did not change the
fault. No `CYCLONEDDS_URI` was set. Domain 91 isolated the existing discovery
traffic and allowed B to complete; the additional Fast DDS domain-91 run makes
the reported RMW trend comparison like-for-like. This DDS-domain crash is
separate from the vrpn_mocap memory-growth investigation.

An initial supervisor attempt also exposed a Foxy parameter precedence trap:
when the containment file contained `server: localhost` and CLI supplied the
real server, the parameter service later showed the CLI value but the already
constructed connection used localhost. The containment file now omits
`server`/`port`, the launch or supervisor supplies them exactly once, and every
counted run logged the expected endpoint and `vrpn_connected=1`.

### Conclusion and operating recommendation

The most likely source-level OOM path is an anomalous sensor index expanding
the ROS publisher vector and then VRPN's own sensor callback array. That path is
now bounded and tested, but no anomalous live packet was observed, so the
historical root cause is not proven. Unique dynamic sender names and RMW-side
behavior are not supported by these containment traces but remain unproven for
the unrestricted upstream configuration.

The final strict allowlist/pose-only artifact was stable for at least 15
minutes under both actually loaded RMW implementations, with VRPN connected
and both pose publishers present at every five-second diagnostic. This proves
the bounded operating mode for the tested server state; it does not prove the
historical packet or component that initiated the unrestricted OOM.

Continued MoCap synchronization is recommended only with the final
`g1_body`/`g1_pelvis_calib` pose-only containment config and bounded supervisor.
Do not resume unrestricted all-tracker/all-message collection until the root
cause is independently reproduced with a safe synthetic/loopback input. The
cooperative in-process watchdog is useful but the supervisor's exact-PID RSS
polling and address-space limit remain required for the stated safety bound.

Final offline validation passed all 15 CTest entries. `colcon test-result`
reported 106 tests, 0 errors, 0 failures, and 0 skipped, including the real
Tracker destructor/callback test, loopback malformed-sensor tests, containment
schema, watchdog, supervisor, import/link smoke tests, and linters.

Final result: `CONTAINMENT_PASS_ROOT_CAUSE_OPEN`.

No G1 connection, Unitree SDK/RPC call, robot command, ROS control publisher,
or robot motion was executed during this work.
