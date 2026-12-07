# Native tiny critic

All new edge critic code is C++. Python model definition, training, Modal jobs,
and export live in [`models/critic`](../../models/critic/README.md).

The native library loads separate vision and temporal-head engines, validates
model hashes and exact tensor shapes, caches a fixed-size feature history, and
emits timestamped experimental scores. A bounded worker utility replaces queued
work with the latest request and invalidates results across resets or expiry.
Inference is not part of the realtime kernel ABI.

No classifier is installed before a Harness Profile is configured. The native
runtime is installed once; each relevant profile revision then builds a
content-addressed proposition bank on the edge. Adding a proposition,
accepting a failure snapshot, changing task/embodiment context, or linking a
recovery produces a new generation atomically with the profile revision.

The first-deploy encoder is `role_window_stats64_v1`: a deterministic C++
encoder over the final causal second of joint state, action and raw camera data.
Accepted MCAP moments are compiled into at most four normalized centers per
proposition. The live observer runs the same encoder, masks features to each
proposition's declared roles, and evaluates at the fastest declared MUST rate.
Adding an empty proposition disables the whole generation until it has an
accepted example, so an old model can never silently omit a new guard.

Scores are uncalibrated cosine similarity, not posterior probabilities. The
existing learned TinyCLIP/TensorRT path remains the intended encoder upgrade;
its artifact can replace this fixed 64-D encoder without changing the dynamic
bank lifecycle.

## Build on Jetson

Use the TensorRT version provided by the installed, supported JetPack stack.
The backend targets the TensorRT 10 named-tensor/enqueueV3 API. Generate the
repository's protobuf code and install the existing edge dependencies first,
as described in the edge README.

```bash
source /opt/ros/jazzy/setup.bash
cmake -S edge -B edge/build \
  -DHARNESS_WITH_ROS2=ON -DHARNESS_WITH_TENSORRT=ON \
  -DHARNESS_BUILD_TESTS=ON
cmake --build edge/build -j 2
ctest --test-dir edge/build --output-on-failure
```

Build engines from the exported bundle **outside active policy operation**.
The following assumes `trtexec` is available on PATH from the target SDK:

```bash
trtexec --onnx=/models/critic/vision.onnx \
  --saveEngine=/models/critic/vision.engine --fp16 \
  --memPoolSize=workspace:32 --skipInference
trtexec --onnx=/models/critic/head.onnx \
  --saveEngine=/models/critic/head.engine --fp16 \
  --memPoolSize=workspace:32 --skipInference
edge/build/harness_critic seal-engines /models/critic
```

Sealing records the engine hashes against the exported manifest. It establishes
identity, not numerical parity or physical validation. Engine deserialization
and IO checks fail for incompatible engines; engines are specific to the target
hardware/software stack. Verify TensorRT/PyTorch accuracy after conversion.
The graph IO must remain linear float32; FP16 is permitted internally.

The backend preallocates device IO buffers and binds tensors during loading.
It uses a low-priority nonblocking CUDA stream and synchronizes only its own
stream. This is a scheduling hint, not isolation from the VLA. TensorRT runtime
workspace, context memory, CPU decoding, and shared memory bandwidth must all
be measured alongside the policy. No Jetson timing or memory result is claimed
from the Mac CPU tests.

## Replay a recorded window

```bash
edge/build/harness_critic replay /models/critic tensorrt \
  /data/evidence.mcap edge/observation/so101.json
```

Each output line contains `t_ns`, `epoch`, validity status, evidence scores,
and `source: experimental_critic`. No controller commands are generated.
Missing/stale required streams emit `insufficient_evidence`; warmup emits
`warming_up`. Scores only appear for valid windows. The evidence scores use a
sigmoid and are explicitly not calibrated confidence.

The native MCAP reader uses ROS2 `rosbag2_cpp` and CDR decoding. Use completed
single-epoch Harness exports, not a recording mixing reset clocks. It accepts
raw `sensor_msgs/Image`, `JointState`, `Float64MultiArray` commands, `Imu`, and
`WrenchStamped`. Arbitrary sensor schemas need explicit additional decoders.
Images are encoded at the configured sampling rate; reused frames reuse cached
features. Required-topic freshness checks apply to receipt and source stamps.

## Native CPU development backend

Install an ONNX Runtime C++ SDK separately, then point CMake to its headers and
library. This does not embed or invoke Python:

```bash
cmake -S edge -B edge/build \
  -DHARNESS_WITH_ONNX=ON \
  -DONNXRUNTIME_INCLUDE_DIR=/opt/onnxruntime/include \
  -DONNXRUNTIME_LIBRARY=/opt/onnxruntime/lib/libonnxruntime.so
cmake --build edge/build -j 2
```

The same replay command can use `onnx` instead of `tensorrt` when ROS2 was also
enabled. Without ROS2, the native `score` and `encode` diagnostics still work:

```bash
edge/build/harness_critic inspect /models/critic
edge/build/harness_critic score /models/critic onnx /data/window.f32
edge/build/harness_critic encode /models/critic onnx /data/image.rgb 640 480 /data/features.f32
```

`window.f32` is a little-endian float32 concatenation of the exported window's
`vision`, `camera_mask`, `sensors`, `joint_mask`, and `step_mask` tensors, each
in row-major order without a batch dimension. Dimensions come from the hashed
bundle contract. It is a diagnostic interchange, not a replacement for MCAP.
`encode` accepts tightly packed RGB8 and writes 5×256 float features.

Both inference backends are opt-in. The default edge build still compiles and
tests the new tensor, preprocessing, and worker code without either SDK.

## Profile trigger settings

The authenticated model delivery includes `runtime_policy` from the assigned
profile's `configuration.critic_runtime_policy`. Settings survive model
replacement and participate in the edge cache identity, so changing them
reloads the observer even when the weights are unchanged. Existing profiles
without settings retain their previous trigger defaults.

```json
{"candidate_threshold":0.9,"candidate_cooldown_ms":5000,
 "recovery_cooldown_ms":5000,"clear_stability_ms":1000}
```

Candidate scores must be strictly above the threshold. A continuous positive
produces one candidate; rearming requires known clear scores for the specified
stability interval. Missing evidence never rearms an incident. Crossings
suppressed during a configured cooldown do not queue delayed alerts.

An approved recovery suppresses candidate captures while it owns authority.
Scoring and recovery exit evaluation continue. After successful handback,
capture and cross-proposition recovery dispatch snooze for the configured
recovery cooldown. This setting grants no recovery authority: an exact approved
bundle, workcell binding and ready executor remain required.

## Remaining acceptance work

The live proposition bank now creates review candidates, but remains shadow
only. The ROS2 MCAP integration test runs on the Linux release job; the first
robot deployment still needs measured scheduler jitter, CPU use and nuisance
candidate rate under the real policy. The learned ONNX/TensorRT replacement
still needs trained weights, target engine generation, invariance validation
and on-device timing admission. Runtime recovery activation additionally
requires the separate controller and approval contracts.
