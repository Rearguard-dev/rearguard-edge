# Live observation and pending proposals

For the persistent candidate → failure/guidance → demonstration → approval →
deployment flow, see [the edge profile workflow](WORKFLOW.md). It adds a local
transactional profile store, MCAP window export and explicit integration ports.
The original session-only commands below remain available.

`rearguard observe` runs a ROS 2 observer alongside the policy. It records
camera images, measured joints and issued actions continuously into rosbag2.
An operator marks a window, reviews its evidence, then promotes it to a failure.
Promotion creates two pending review drafts: one for a critic and one for a
recovery. Neither draft contains executable code or changes the active profile.

This is an operator-assisted workflow. An empty critic list does not detect
semantic failures automatically. A perturbation alone is not proof that a task
failed. The capture trigger is explicitly `operator_mark`; promotion records
the operator's identity and description. Draft generation uses a fixed review
template, not a VLM or an inferred recovery policy.

## Build

This section is for source validation on a Linux ROS 2 Jazzy development
machine. It must not be used to deploy a production edge. Production upgrades
are published with `deployops/export_harness_release.sh`, then installed only via
`rearguard uninstall` and `https://rearguard.dev/install` so the signed release
manifest, runtime dependencies, cleanup and supervisor lifecycle all follow the
same path.

For local validation:

```bash
cd ~/retry.world
source /opt/ros/jazzy/setup.bash
sudo apt-get install -y nlohmann-json3-dev libsqlite3-dev libssl-dev ros-jazzy-rosbag2-storage-mcap
cmake -S edge -B edge/build -DHARNESS_WITH_ROS2=ON -DHARNESS_BUILD_TESTS=ON
cmake --build edge/build -j 2
ctest --test-dir edge/build --output-on-failure
```

Use `~/retry.world/edge/build/rearguard` below. An older installed
`~/.harness/bin/rearguard` may contain an older implementation. Observation
and workflow are native C++ under [native/](native/), called directly by the
CLI; no Python interpreter or Python adapter is launched or installed.
`HARNESS_WITH_ROS2=ON` compiles the `rclcpp`/`rosbag2_cpp` integration, and its
binary requires the sourced ROS environment. The default `OFF` build supports
offline profile review and saved session inspection without ROS; live commands
and MCAP export explain how to enable the ROS build. CMake installs only the
example JSON configuration under `share/harness/observation`.

Existing SQLite stores, artifact references, request receipts and session JSON
remain readable. Use a fresh session directory for new recordings. All
observation commands print JSON; ROS may also print its own log messages.

The native implementation is split into `common` (JSON/hash/config handling),
`evidence` (window timing and coverage), `store` (SQLite review transactions),
`runtime` (adapter interfaces and supervision), `recording` (ROS bag segments
and MCAP export), `recording_upload` (durable R2 publication), `ros`
(subscriptions and request transport), and `commands`
(CLI dispatch). ROS libraries link to the observation layer, never the kernel.

CTest runs the C++ evidence/workflow tests. A ROS-enabled build also runs a real
MCAP round-trip test. To exercise a local DDS observer with synthetic messages,
run `edge/build/harness_observation_ros_tests --live` after sourcing ROS. It uses
domain 97 and temporary files; it does not drive a robot or replace the SO-101
simulation check.

## SO-101 walkthrough

In **each Linux terminal**, use the same ROS environment as the bench:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=71
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
cd ~/retry.world
CLI="$PWD/edge/build/rearguard"
SESSION=/tmp/so101-observation-01
```

Choose a new `SESSION` directory for each attempt. Existing evidence is never
overwritten. The observer does not need the controller workspace overlay and
may start before the simulator. If you use a nondefault RMW implementation,
export the same `RMW_IMPLEMENTATION` in each terminal.

**Terminal 1: inspect the empty observation profile and activate the observer.**

```bash
"$CLI" observe profile --config edge/observation/so101.json
"$CLI" observe start --config edge/observation/so101.json \
  --session "$SESSION" --domain-id 71 --wall-timeout 1800
```

The profile shows `mode: observation_only`, `critics: []`, `recoveries: []`,
the joint order and the actual topic bindings. This is an observation
configuration, **not** a kernel `HarnessProfile` and cannot be passed to
`rearguard validate` or used as an actuator enforcement profile.

**Terminal 2: run the policy and simulator.**

```bash
./deployco/sim/robot_bench/run.sh --robot so101 --task pick_place \
  --domain-id 71 --headless --record
```

Use `--gui` from the Ubuntu desktop to see Gazebo. `--observer-view side`
adds `/observer_camera/image_raw` for human viewing. `--validate-policy`
additionally runs the benchmark evaluator; its private object-pose topic
is never consumed by this observer. The bench's existing completion/timeout
behavior still applies. `--sim-only` is useful for viewing the scene, but
cannot produce a promotable action/sensor window without a policy publishing
commands. The observer remains alive when the bench exits.

**Terminal 3: check coverage before disturbing the live run.**

```bash
"$CLI" observe status --session "$SESSION"
```

Wait until all four topics have publishers and increasing message counts.
`heartbeat_age_wall_s` should be small. Then, while the policy is attempting
the pick:

```bash
./deployco/sim/robot_bench/perturb.sh push_object
"$CLI" observe capture --session "$SESSION" --before 5 --after 3 \
  --label "Inspect the pick attempt around the observed cube displacement"
"$CLI" observe windows --session "$SESSION"
```

`perturb.sh` resolves the latest bench run and its Gazebo partition as before;
use its `--run` option for concurrent runs. The harness never reads that
partition, the perturbation log, `/robot_bench/events`, or simulator poses.

Capture returns a `w-...` ID with `status: collecting`. Five seconds of
pre-context and three seconds of post-context are requested in **ROS time**.
On a slow simulator, collecting three simulated seconds may take much longer
than three wall seconds. Wait for `window_ready` in Terminal 1, or run
`windows` again until its status is `ready`.

Review the actual camera view and the window's topic coverage. If it depicts
a failure, promote that specific ID, describing what you observed:

```bash
"$CLI" observe promote --session "$SESSION" --window w-REPLACE_WITH_ID \
  --operator alex --description "REPLACE with the failure observed in this window"
"$CLI" observe proposals --session "$SESSION"
"$CLI" observe profile --session "$SESSION"
```

The observer acknowledges the failure ID over ROS 2. `proposals` shows two
`pending` drafts linked to that failure and window; `executable` and
`acceptance_enabled` are false. The profile still contains zero critics and
recoveries. Stop here for this stage. Ctrl-C Terminal 1 closes the rosbag.

## Evidence and ROS contract

The session contains `session.json` (bindings/domain/RMW/config), `state.json`
(heartbeat, coverage, windows, failures, proposals), `events.jsonl` (audit
events), and `rosbag2/` (a bounded incident pre-roll containing received
messages, clock and audit events). `recording.json` indexes the currently
retained chunks by clock epoch and timestamp. New runs default to MCAP
(`--storage sqlite3` remains available); ROS needs its MCAP storage plugin for
MCAP recording/export. The observer rotates at two seconds or 32 MiB and
retains the latest thirty seconds so a five-second post-roll cannot evict the
required pre-roll. A detected or operator-reported incident is exported as an
exact fifteen-second content-addressed window from ten seconds before the mark
through five seconds after it. Only this incident artifact,
not the rolling pre-roll, uses the asynchronous verified R2 flow in
[`strategy/docs/r2-recording-pipeline.md`](../../strategy/docs/r2-recording-pipeline.md).
`cloud-recordings.json` is a durable per-incident operation journal containing
attempt counts, local/object paths, grant expiry, state, and the last error.
Upload stalls cannot block observation, workflow sync, service status
maintenance, or pre-roll eviction. Inactive pre-roll is removed after all
incident windows have been exported. Exact fifteen-second incident artifacts are
the only durable edge recordings and remain available to the workflow for
review, critic compilation, or recovery authoring.
The uploader continues draining while capture is paused, and the observer
resumes after free space rises above the 1 GiB safety floor.
Unclosed/crashed sessions must be treated as incomplete; check the heartbeat,
observer status and rosbag integrity before relying on them.

Bag timestamps are ROS receipt time; original message headers preserve source
time. Window coverage also records monotonic receipt times. Headerless action
arrays have `source_ns: null`: they cannot establish VLA inference latency.
The configured joint order supplies their otherwise unnamed joint binding.
For a VLA publishing named, stamped trajectories, configure
`trajectory_msgs/msg/JointTrajectory` instead; this adapter expects full joint
position targets in configured order. Inference-start/finish telemetry and
the precise image a VLA consumed require instrumentation at that policy's
boundary; observing its output and camera topics alone cannot establish them.

ROS callbacks hand serialized messages to a bounded receive queue; recording,
filesystem synchronization and workflow transactions run on a separate consumer
thread. Bag and coverage timestamps come from reception, including when disk
work briefly delays processing. The queue holds at most 64 MiB or 4,096 tasks;
overflow fails the observer explicitly instead of admitting incomplete evidence.
`state.json` exposes `receive_queue` occupancy, high-water marks and processing
lag. Periodic work is coalesced and inference ticks delayed over 100 ms are
skipped rather than replayed. This absorbs short processing stalls; it does not
replace coverage checks or guarantee delivery from a best-effort ROS publisher.

For a manual end-to-end stress test, `tests/observer_pipeline_soak.py` runs
three ten-second motion episodes over 130 seconds on isolated ROS domain 197.
It uses generated 640×480 JPEGs, the supplied trained bundle in shadow mode,
a fresh local profile, and a loopback upload mock with a lost completion
acknowledgement. It never reads real camera pixels or device credentials and
must never be pointed at the production profile directory as its output root.
Build `harness_recording_upload_fixture`, compile `tests/slow_status_fsync.c`
as a shared library
(`cc -shared -fPIC tests/slow_status_fsync.c -o /tmp/slow-status-fsync.so -ldl`),
then see the Python script's
`--help` for explicit input/output paths. Source ROS before running it with a
Python environment containing rclpy, rosbag2_py, numpy and Pillow. Its report
records actual exported sample counts, upload acknowledgements, MCAP receive
gaps, model activity and queue limits. `--min-samples 0` is for measuring the
old-binary control; the candidate must pass the default three-sample gate.
Use `--duration 155 --with-candidate` to additionally test candidate registration
and incident export after the three ordinary sample windows.

Subscriptions use the ROS sensor-data QoS (best effort, volatile) to receive
ordinary sensor and reliable action publishers without requiring those
publishers to change. This may drop messages. Coverage is the evidence
actually received, not a lossless-capture guarantee. At least two valid
messages from every required topic must occur within a window for promotion.
Inspect `observed_span_ns`, first/last stamps and counts: this minimum check
does not guarantee uninterrupted coverage or certify the failure description.
A backwards ROS clock jump starts a new epoch and invalidates windows still
collecting. Shutdown marks unfinished windows `incomplete`.
Capture now checks clock/source/receipt freshness, and a clock stall marks
open windows incomplete after fifteen wall seconds. An empty session argument
is rejected before any files are created.

Capture/promotion requests and acknowledgements use `std_msgs/msg/String`
with a version-1 JSON envelope on session-specific
`/rearguard/observation/s_<session-id>/requests` and `/responses`. Requests carry
a unique `request_id`; the client retries that ID while waiting up to 15 wall
seconds. Recent requests are deduplicated; repeated promotion of a window
returns the original failure. Audit events publish on the matching `/events`
topic and are also recorded. Local `status`, `windows` and `proposals` are
artifact queries and still work after the observer stops.

## Physical robot and local VLA

The production service compiles its observation binding from the setup scan:
the sampled joint-state topic and order, raw cameras, optional command stream,
and an actually sampled `/clock` determine the binding. The accepted result is
frozen per profile and hashed with its evidence; cloud embodiment labels never
select a runtime preset. Explicit JSON files remain useful for isolated
development and simulation rigs. Run in the robot's actual ROS domain and
middleware environment. No Gazebo library, policy source import, action
publisher, controller-manager service or actuator interface is required by
the observation component.

Implemented locally with core unit tests and a C++ CLI build. Live Jazzy
recording and SO-101 perturbation acceptance remain to be run on Linux.
