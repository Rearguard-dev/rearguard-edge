# Kernel integration and development

For installing and operating the edge client, see the [CLI guide](../README.md).
This reference covers the native kernel, its integration contract and source builds.

The kernel is a C ABI shared library with profile validation, value-range
projection, inference/critic budget accounting, transfer between nominal,
recovery and fallback bands, and MCAP enforcement evidence. Recovery activation
also depends on approved artifacts and the robot's ready hardware integration;
linking the kernel does not by itself authorize a physical recovery.

## Integrating

| Consumer | Mechanism |
|---|---|
| C / C++ | `#include <harness/harness_kernel.h>`, link `-lharness_kernel` |
| Rust | `bindgen`, or a hand-written `extern "C"` block |
| Go / Python / anything | FFI against the header |
| ROS 2 | `ros2_control` controller plugin — see [`ros2/harness_controller/`](../ros2/harness_controller/) |
| a critic | your own shared library implementing `harness/harness_critic.h`, loaded independently of the kernel |

**Check `hk_abi_version()` before any other call.** A mismatch means you were
compiled against a different contract, and proceeding would misread the
envelope. The exported surface is exactly seven functions:

```c
hk_abi_version  hk_create  hk_destroy  hk_gate
hk_submit_proposal  hk_report_budget  hk_last_error
```

## Compatibility

Three version numbers move independently, on purpose:

- **Release version** — tagged artifact builds pass the deployment version to
  CMake as `HARNESS_VERSION`; the library, static library, CLI and package name
  all derive from it, so publishing a new version requires no source edit.
- **`HK_ABI_VERSION`** (and `HKC_ABI_VERSION` for critics) — bumped on any
  header change. A kernel patch release must not force you to recompile, so
  this is deliberately not tied to the release version. The release build fails
  if the header and the library-reported version (`rearguard abi`) disagree.
- **`schema_version`** on `HarnessProfile` — protobuf field numbers are
  **permanent**, never reused and never renumbered. Your ingest must be able to
  decode episode files written by kernels *older* than the one you run. `buf
  breaking` enforces this mechanically in CI.

## Guarantees

- **No allocation on the decision path.** `hk_gate` writes through
  caller-owned buffers. At 1 kHz an allocator is exactly the unbounded-latency
  component Isolation exists to exclude. A test replaces global `operator new`
  and asserts the count is zero.
- **No exceptions across the ABI.** Every entry point is `noexcept`; the
  `extern "C"` layer catches everything at the boundary. An exception escaping
  into your process is undefined behaviour.
- **Bit-identical replay.** Compiled with `-ffp-contract=off` and
  `-fno-fast-math`, both load-bearing rather than stylistic: GCC otherwise
  contracts `a*b+c` into an FMA, changing the last bits of `margin` and
  silently breaking agreement with the rig that derived your thresholds.
  `isolation_check.sh` asserts both flags are present, and they are inside the
  build cache key. `rearguard diff` and `verify --expect-hash` are how you
  check that property yourself.
- **Only the C ABI is exported.** The shared library's dynamic symbol table
  contains exactly the seven `hk_` functions and nothing else — no C++ symbols,
  no protobuf symbols. A leaked C++ symbol would tie you to our compiler, our
  standard library and our exact protobuf version, which is the coupling the C
  ABI exists to prevent. `isolation_check.sh` asserts the surface on every
  build. Production edge releases target Linux x86_64.
- **Fail closed.** A profile that violates any of the eleven structural
  constraints (C1–C11) is rejected, not accepted with a warning. `hk_create`
  re-validates defensively even though the CLI already did.
- **Dropping evidence never blocks the gate.** When the event sink is full the
  kernel counts the loss and carries on. `rearguard verify` reconstructs how
  much was lost from sequence-number gaps, independently of the file's own
  accounting.
- **Auditable in isolation.** `schemas/` + `edge/` build as a standalone pair
  with no network and no `FetchContent` — the property that keeps this
  extractable for source escrow or third-party audit. the compiler and system dependencies must be provided by the build environment.
  See [CMakeLists.txt](../CMakeLists.txt) for the complete dependency contract.

## Value-range gate limitations

- **NaN is admitted ungated.** `hk_gate` evaluates only value range. For a NaN
  candidate, `margin` is NaN, `NaN < 0.0` is false, so no violation is
  recorded and the NaN propagates to the actuator — and poisons the cached
  last-admitted value. Infinities, being ordered against the bounds, *are*
  clamped correctly. The asymmetry is pinned by a characterization test that
  will fail the moment a finiteness predicate lands, rather than living in a
  comment. Do not rely on the gate to reject non-finite commands.

## Build from source

Use a C++20 toolchain, CMake 3.22 or later, protobuf/protoc, yaml-cpp,
nlohmann-json, SQLite3, OpenSSL and libcurl. Schema generation also requires Buf.
Tests require Python 3; Ninja is optional. ROS-enabled builds require ROS 2 Jazzy,
its MCAP storage plugin and the packages declared in
[install_runtime_deps.sh](../scripts/install_runtime_deps.sh).

Run from this repository's edge root: `edge/` in the monorepo, or the root of
`rearguard-edge`. The downstream repository includes `schemas/`; the monorepo
keeps it beside `edge/`.

```bash
SCHEMAS_DIR=schemas
[ -d "$SCHEMAS_DIR" ] || SCHEMAS_DIR=../schemas
(cd "$SCHEMAS_DIR" && buf generate \
  --template '{"version":"v2","plugins":[{"protoc_builtin":"cpp","out":"gen/cpp"}]}')
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
./scripts/isolation_check.sh
./scripts/check_dependency_rules.sh
```

The default build supports local inspection and offline diagnostics. For live
ROS observation, source Jazzy and configure with `-DHARNESS_WITH_ROS2=ON`.
The production recovery transport also uses `-DHARNESS_WITH_RECOVERY_ROS=ON`;
model runtime flags and dependencies are set by the
[release workflow](../.github/workflows/release.yml).

## Release and delivery

Development belongs on the MacBook's `production` branch. In the monorepo,
`deployops/export_harness_release.sh` exports the committed `edge/` contents to
the root of the downstream release repository and vendors the matching schemas.
That includes `README.md`, this reference, the CLI and the release workflow.
The exporter preserves downstream history, asks for a new version, and pushes a
tag that triggers the Linux x86_64 build.

The [artifact builder](../scripts/build_artifact.sh) checks a clean source tree,
builds and tests the native runtime, runs a separate sanitizer build, checks ABI
and release versions, then packages the binaries and a SHA-256 manifest. The
[isolation check](../scripts/isolation_check.sh) independently builds/tests the
extracted sources and checks the exported C ABI.

A client installs published release artifacts through the installer and receives
installed updates through `rearguard update`. Do not deploy locally built
replacement binaries or edit source on the Linux deployment laptop. DeployCo
policy launchers, provider SDK adapters and development credentials stay outside
the client edge package.

Further references: [recovery library](recovery-library.md),
[recovery adapters](recovery-adapters.md),
[recovery integration](recovery-integration.md), and
[native critic tools](tiny-critic.md).
