# Edge profile lifecycle

## Observe versus workflow

`observe` is the live data plane: it subscribes to ROS 2, validates freshness,
records MCAP, runs the installed shadow critic, and freezes bounded evidence
windows. `workflow` is the durable control plane: it owns the versioned
profile, candidates, approvals, artifact hashes, deployments, receipts, and
cloud synchronization. The service runs both; normally an operator should not
start either one by hand.

```text
profile + ROS/MCAP -> per-profile critic -> evidence window
  -> pending candidate OR declared match to an approved recovery
  -> approved runtime gate -> recovery controller -> enforcement record
```

No bootstrap classifier is installed. A workflow with incomplete task,
embodiment, or proposition context records ROS/MCAP but does not infer. Every
relevant profile mutation compiles a new content-addressed proposition model in
the same SQLite transaction as the new revision. A generation stays dormant
until every proposition has an accepted MCAP example and all declared roles are
supported. Only a deployment marked
`deployment_validated` may route a detection to an existing
immutable approved bundle, by exact evidence class or an explicitly approved
semantic alias.

Active enforcement remains fail-closed: activation still requires an approved
bundle, a hash-verified critic artifact, and a ready recovery-controller
adapter. Once active, the runtime durably queues the start and terminal result
(`completed`, `fallback`, `timed_out`, or `aborted`) in SQLite. Workflow sync
uploads those records through the device-authenticated enforcement endpoint;
an outage leaves them queued locally.

This implements the edge half of the product flow:

```text
local critic adapter → candidate window → pending profile review
    → user accepts failure + text guidance
    → MCAP + guidance generation request
    → external demonstration + critic/recovery artifacts + validation report
    → user approves the exact bundle → installed runtime configuration
    → adapter readiness check → local recovery supervision
```

The recovery controller and learned ONNX/TensorRT adapter remain explicit C++
placeholders in [native/runtime.hpp](native/runtime.hpp); they do not report
readiness or silently acknowledge actuator operations. For first deployment,
the edge compiler and observer share a deterministic 64-D role-window encoder.
Accepted MCAP windows become bounded proposition centers and an executable
shadow generation. This path can create review candidates but cannot authorize
recovery. The trusted internal Modal generator calls the recovery model; no
behavior-cloning training is performed here.

The current CLI can complete review and local installation with externally
provided artifacts. Installed configurations report `installed_not_enforcing`.
Activation is refused while the inference/controller placeholders remain.
The existing effort-output kernel controller is not connected to SO-101's
position interface by this workflow. `Runtime` is a supervisory coordinator;
the eventual controller adapter must implement exclusive command ownership,
realtime gating, fallback and policy reentry for the associated controller.

## Start a persistent profile and a recording session

For an installed edge client, no repository checkout or `edge/` directory is
required:

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=71
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
STORE="${XDG_STATE_HOME:-$HOME/.local/state}/rearguard/profiles/so101"
SESSION=/tmp/so101-workflow-01
ROBOT_ID=REPLACE_WITH_THE_ROBOT_UUID_FROM_THE_WEB_URL

rearguard workflow init --store "$STORE" --config so101
rearguard observe start --config so101 \
  --store "$STORE" --session "$SESSION" --domain-id 71 --storage mcap
```

Run `init` only once for a profile. The store survives simulator and observer
restarts; each observer session still needs a new directory. Other terminals
must set their own `CLI`, `STORE`, `SESSION` and ROS environment. The default
recording format is now MCAP and needs the ROS 2 MCAP storage plugin. If it is
unavailable, `--storage sqlite3` permits recording, but exporting a window to
MCAP still requires that plugin. No format fallback happens silently.

In a separate terminal, start the native workflow connector against the same
store. It reads the paired-device credential written by `rearguard connect`,
uploads new canonical profile revisions, polls revision-bound web commands,
applies them through the transactional store and reports receipts:

```bash
rearguard workflow sync --store "$STORE" --robot-id "$ROBOT_ID"
```

`workflow sync-once` performs one upload/poll/apply cycle for diagnostics and
automation. `--credentials FILE` overrides the default
`~/.config/rearguard/device.json`; `--backend-url URL` targets a different
HTTPS backend. The long-running connector sends a heartbeat snapshot every 30
seconds, retries failures with bounded backoff and stops cleanly on Ctrl-C.
Command receipts remain in the local SQLite store until an HTTPS upload
succeeds, so a disconnect or process restart after local application cannot
lose the backend acknowledgement.

Run Foxglove, SO-101 and perturbations as in the existing walkthrough. No
Gazebo poses or perturbation events are passed to the critic adapter. It
receives topic/type/CDR samples with ROS receipt time and epoch, plus the robot
binding. The in-memory inference context is bounded to 20 ROS seconds and
16 MiB (whichever limit is reached first); it may be shorter than the disk
recording. Full evidence is recorded to disk independently.

To exercise the downstream candidate interface deterministically while a policy
and sensors are live:

```bash
"$CLI" observe candidate --session "$SESSION" \
  --evidence-class target_moved --confidence 0.9 --before 10 --after 2
```

This explicitly records `source: test_injection`; it is not a model result or
proof of failure. A real adapter returns `Detection(detector_id,
evidence_class, confidence, before_s, after_s, source)` instead. Candidate
marks from the same detector/evidence class have a ten-second ROS cooldown.
The ordinary `observe capture` path also registers completed windows for
review when a store is attached, labeled as `operator_mark`.

Capture is refused if required streams are missing/invalid, their receipt
ages exceed ten wall seconds, source stamps are more than five ROS seconds
old (or one second in the future), or the clock has not advanced for ten
wall seconds. If the clock stops during collection, the window becomes
`incomplete` after fifteen wall seconds. A reset invalidates open windows.

## Candidate → confirmed failure and guidance

The authenticated web flow can now initiate the same capture with a
revision-bound `report_incident` command. The workflow connector resolves the
currently active observer session and publishes the capture request locally;
the browser never supplies the ROS timestamps. The standard window spans
exactly fifteen seconds: ten seconds before the
edge-authored incident mark and five seconds after it. Camera, joint-state,
command, and controller messages are clipped from the same ROS-time interval
and retain their original timestamps. Its snapshot progresses through
`incident_requests.<window-id>` from `collecting` to
`preparing_evidence` and `ready`, at which point the linked candidate can be
reviewed. The evidence snapshot is shown before classification, description,
proposition attachment, or recovery guidance. An operator report is only a
capture request and never implies approval. The stable cloud request ID is persisted with the edge window before
acknowledgement, so connector retries recover that same mark instead of
creating a second window; completed commands also replay their durable receipt.

During acceptance the operator can pass `proposition_id` to attach the exact
window to an existing proposition, or `new_proposition` with an ID and
description to create and attach one atomically. The generated proposition
scope uses the profile's required bound modality roles; its timing defaults are
conservative placeholders that remain subject to later profile refinement.

The native workflow also supports proposition definitions before any failure
exists. `workflow apply --operation add_proposition` accepts a payload such as:

```json
{
  "proposition_id": "tracking_divergence",
  "description": "Commanded motion diverges from measured motion",
  "candidate_threshold": 0.95,
  "scope": {
    "required_hz": 200,
    "max_input_age_ms": 10,
    "required_roles": ["joint_state", "action"]
  }
}
```

The profile stores `propositions` keyed by ID, with empty `snapshots` and a null
`recovery`. Include `proposition_id` in an `accept_failure` payload to append
the exact accepted MCAP artifact and window. Legacy acceptance without that
field remains supported but does not assign the failure to a guard.
`link_proposition_recovery` requires `proposition_id`, `bundle_id` and the exact
approved `content_hash`; the bundle must originate from that proposition's
accepted evidence. A link does not activate the controller.

The only path that can bypass a new operator approval is a validated
`trained_critic` detection whose exact proposition ID meets that proposition's
candidate threshold and whose linked recovery still names an approved bundle
with the exact stored content hash. Labels or semantically similar evidence
classes cannot borrow another proposition's recovery authorization.

`set_critic_context` accepts `{"context": <CriticContext v1>}` to store task and
embodiment inputs. Context compilation verifies these against the observation
binding. Proposition changes require rebuilding the scoring bank; context edits
produce a new generation while reusing immutable snapshot embeddings. These
operations are available through native `workflow apply`. The live first-deploy
encoder is wired to this contract; web authoring and the trained v2
ONNX/TensorRT encoder are not yet wired to it.

After `candidate_pending` appears in the observer terminal:

```bash
"$CLI" workflow show --store "$STORE"
```

Find the `c-...` ID in `candidates`. Its status is `pending_review`, with the
window, topic coverage, detector identity and confidence. Export the exact
window's recorded ROS messages and attach their content hash:

```bash
"$CLI" workflow export-window --store "$STORE" \
  --session "$SESSION" --candidate c-REPLACE
```

Recording is split into closed five-ROS-second segments, and a segment closes
when a window becomes ready. Clock epochs never share a segment. Export reads
closed segments for that epoch, selects the requested ROS timestamps, checks
required topic counts and writes a standalone MCAP. This works while recording
continues. It preserves source header timestamps inside the original CDR.

Review that MCAP in Foxglove before classifying the candidate. Save a JSON
payload file, for example `accept.json`:

```json
{
  "candidate_id": "c-REPLACE",
  "description": "Describe the failure actually observed",
  "guidance": "Describe the desired behavior in this edge case"
}
```

Then submit the review. Use the current `revision` from `workflow show`:

```bash
"$CLI" workflow apply --store "$STORE" --operation accept_failure \
  --payload accept.json --actor alex --expected-revision 2
```

This returns the failure ID. An unconfirmed or incomplete window cannot pass
this step. `reject_candidate` accepts `candidate_id` and `reason`. The legacy
`observe promote` command still belongs to the earlier session-only template
demo; use `workflow apply --operation accept_failure` for this persistent flow.

## Submit a library recipe without generation

For the five supported library actions, accept the recorded failure with an
explicit `proposition_id` first. Its configured action is an authoring choice;
the recipe still requires exact workcell parameters and external validation.

```bash
# recipe-request.json contains {"failure_id":"f-REPLACE"}.
"$CLI" workflow apply --store "$STORE" --operation request_recipe \
  --payload recipe-request.json --actor operator --expected-revision REVISION
"$CLI" workflow recipe-request --store "$STORE" --job job-REPLACE \
  --out /tmp/recipe-validation
"$CLI" workflow recovery-capabilities --store "$STORE"
```

The request is `awaiting_recipe_validation`. It contains the accepted evidence,
proposition, guidance revision, exact binding and immutable `input_hash`; no
external generator is queued. Use the installed executable's capability hashes
when authoring the recipe, then validate the exact adapter/workcell integration.
Export does not execute or qualify a recipe.

Import the physical critic reference as `critic_model`, the JSON recipe as
`recovery_model`, and the validation report as `validation_report`, using
`workflow artifact` as below. Submit with `submit_bundle` and the request's
`job_id`. The bundle contains `kind: recovery_action_library`, `job_input_hash`,
`binding_hash`, a nonempty `generator` identifying the authoring tool/version,
the three artifact references `critic`, `recovery`, `validation`, and `contract`.
It has no `demonstration` field. The contract binds `evidence_class` to the
accepted proposition, uses `retry_budget: 0` and `fallback: hold`, and includes
the approved critic entry and exit gates. Recipe stages and handback must fit its
timeout. Unknown actions and structural recipe errors fail submission.

The validation report must contain `kind: recovery_action_library_validation`,
`passed: true`, nonempty `validator`, `binding_hash`, `job_input_hash`,
`evidence_sha256`, `critic_sha256`, `recovery_sha256`, and `contract_hash`, all
matching the request and submitted artifacts. This checks provenance; the
validator remains responsible for capability, simulation and physical evidence.
Compile success does not establish workcell qualification.

The resulting bundle is `pending_approval`. Use the exact-hash `approve_bundle`
and `deploy` steps below. Installation remains `installed_not_enforcing` until
the observer activates the approved critic, environment and executor and reports
its runtime receipt. Changed guidance supersedes the request and bundle.
`halt_until_operator` is terminal and never performs automatic handback.

Cloud request queuing requires migration `0051_recovery_recipe_requests.sql`,
the updated backend, and an edge advertising `recovery_recipe_v1`. Existing
generated-policy requests retain the workflow below.

## Package MCAP + text for the external model

Create a request payload:

```json
{"failure_id": "f-REPLACE", "requested_model": "your-external-model-id"}
```

```bash
"$CLI" workflow apply --store "$STORE" --operation request_demonstration \
  --payload request.json --actor alex --expected-revision 3
"$CLI" workflow generation-request --store "$STORE" \
  --job job-REPLACE --out /tmp/so101-generation-01
```

The output directory contains `evidence.mcap` and `request.json`, with the
failure description, exact text guidance/revision, window, robot/topic
binding, requested model and immutable `input_hash`. The database/service
connector applies and acknowledges the command; `generation-request` writes
the large immutable package locally for a trusted worker. The internal Modal
generator can turn it into a typed recovery draft. Training and validation
must still produce observation/action demonstrations and deployable artifacts.
A text plan or narration alone is not a behavior-cloning demonstration.

## Ingest, review and install a returned behavior

Import each local file. `artifact` copies bytes into a content-addressed store
and returns `{sha256, size, kind}`. Use the returned references in the bundle.

```bash
"$CLI" workflow artifact --store "$STORE" --kind demonstration_mcap --file demonstration.mcap
"$CLI" workflow artifact --store "$STORE" --kind critic_model --file critic.model
"$CLI" workflow artifact --store "$STORE" --kind recovery_model --file recovery.model
"$CLI" workflow artifact --store "$STORE" --kind validation_report --file validation.json
```

The `submit_bundle` payload is:

```json
{
  "job_id": "job-REPLACE",
  "bundle": {
    "job_input_hash": "FROM_JOB",
    "binding_hash": "FROM_PROFILE",
    "generator": "service/model/version",
    "demonstration": {"sha256": "HASH", "size": 123, "kind": "demonstration_mcap"},
    "critic": {"sha256": "HASH", "size": 123, "kind": "critic_model"},
    "recovery": {"sha256": "HASH", "size": 123, "kind": "recovery_model"},
    "validation": {"sha256": "HASH", "size": 123, "kind": "validation_report"},
    "contract": {
      "controller_id": "so101",
      "evidence_class": "target_moved",
      "entry_predicate": "validated_target_displacement",
      "completion_predicate": "validated_target_reacquired",
      "fallback": "hold",
      "confidence_min": 0.9,
      "timeout_ms": 3000,
      "retry_budget": 1
    }
  }
}
```

These contract values illustrate the format; they are not validated SO-101
settings. Predicate names are identifiers the controller adapter must support,
not executable expressions. Opaque model files are never deserialized here.

The validation report must contain `passed: true`, a nonempty `validator`,
`binding_hash`, `job_input_hash`, `demonstration_sha256`, `critic_sha256`,
`recovery_sha256`, and `contract_hash`. Each must match the submitted bundle.
`contract_hash` is SHA256 of UTF-8 JSON with sorted keys, separators `,` and `:`,
and no NaN values (the `workflow.digest` helper). This verifies provenance
consistency, not the truth of an external validation claim. The edge does not
run generated demonstrations in a simulator or certify task safety. MCAP
imports check their file envelope and identity; review/validation must also
check their contents and whether observations/actions form usable examples.

```bash
"$CLI" workflow apply --store "$STORE" --operation submit_bundle \
  --payload bundle.json --actor generation-service --expected-revision 4
```

The returned bundle is `pending_approval`. After reviewing the demonstration
and validation results, approve its exact `content_hash`:

```json
{"bundle_id": "b-REPLACE", "content_hash": "EXACT_REVIEWED_HASH"}
```

```bash
"$CLI" workflow apply --store "$STORE" --operation approve_bundle \
  --payload approval.json --actor alex --expected-revision 5
```

Finally, `deploy` takes `{"bundle_id": "b-REPLACE"}`. It checks all artifact
hashes again and atomically changes the installed deployment pointer:

```bash
"$CLI" workflow apply --store "$STORE" --operation deploy \
  --payload deployment.json --actor alex --expected-revision 6
"$CLI" observe activate --session "$SESSION"
```

The last command currently returns an explicit error because the critic and
controller adapters are placeholders. Installation is real; actuator control
is unavailable. Approval cannot enable placeholders. Old deployments remain
in history; redeploying a still-approved bundle is an explicit rollback.
`deactivate` takes a `reason` and clears the installed pointer. Revising guidance
requires deactivation of that failure's installed behavior first and marks its
older jobs/bundles `superseded`.

## Runtime adapter contract

The critic adapter must load the approved model and return detections for the
configured observation binding. The controller adapter's `prepare` must
verify controller identity, command interface, exclusive authority and all
predicate/fallback identifiers. `begin` must suspend the nominal policy and
acquire recovery authority; `poll` returns `running`, `failed`, or `succeeded`
only after the approved completion predicate passes. `resume` acknowledges
the handoff back to nominal control. `hold` acknowledges applied fallback.

`Runtime` handles rising-edge critic evidence, confidence thresholds, bounded
retries, monotonic-time deadlines, completion/reentry, stale inputs, clock
reset and installed-profile changes. It latches fallback and never reports
that hold succeeded without an acknowledgement. Tests use explicit fake
adapters. Production adapter readiness must remain false until the real
controller path is installed and verified. The observer's supervisory loop
runs approximately once per wall second; hard timing guarantees and command
gating belong in the controller's realtime loop, not in this C++ recorder.

## Database/backend connection

`workflow.sqlite3` is local durable state. A transaction commits the profile
revision, request receipt and outbox event together. Retrying the same exact
`request_id` returns the original result, even after process restart. Reusing
that ID for different content fails; a stale `expected_revision` fails without
changing the profile. Supply `--request-id` when retrying a CLI mutation.

```bash
"$CLI" workflow outbox --store "$STORE" --after 0
```

The output is local audit history: sequence numbers and up to 100 events with
full profile snapshots. Use the last sequence as the next cursor. The sync
connector uploads the canonical latest snapshot, fetches revision-bound backend
commands, and durably reports their receipts; it does not claim that each
historical outbox row was delivered individually.

In service mode, command delivery is event driven. A private database broadcast
is emitted in the transaction that changes saved configuration, enqueues a
command, or changes the selected critic. The backend authenticates the device's
active profile and forwards invalidations over `/harness-profiles/edge/{profile_id}/changes`
as SSE. The connector fetches the durable queue immediately on subscription,
notification and reconnect, and drains revision-bound follow-up commands after
acknowledging each applied update. It does not poll the idle queue every two
seconds. `--interval-ms` now controls local outbox/telemetry servicing; the
30-second snapshot liveness report remains separate. Critic resolution is also
woken by the stream rather than a 60-second polling timer.

Subscriptions are established before the initial catch-up signal. Generations
retain changes arriving during a fetch; duplicate hints coalesce. Streams rotate
every four minutes to reauthenticate device assignment and catch up from durable
state. Failed connections retry with bounded backoff, without enabling a fast
polling fallback. Socket keepalives do not read profiles. Existing approval,
revision, controller ownership and disarmed reconfiguration rules still apply.

Rollout order: apply `db/0058_edge_profile_notifications.sql`, deploy the backend
(including the SSE route, WebSocket dependency and service-role secret), then
release/update the edge. Older edges continue using the existing commands API;
new edges require the notification endpoint for prompt remote-change delivery.

With migration `db/0059_profile_configuration_sync.sql`, edges advertise
`profile_configuration_v1` and receive the entire desired proposition set as
`set_profile_configuration`. The snapshot's `profile_configuration` is the
acknowledged configuration revision, separate from the workflow revision. The
transaction updates additions, removals, definitions, recovery settings and
execution modes together. Stale/reused configuration revisions are rejected.
Empty selection removes all active propositions. Historical incidents,
deployments and archived proposition records remain available for audit.

Mode-only edits preserve evidence and approvals. Definition edits clear active
training examples; recovery-action/settings edits invalidate the old attachment
and supersede its preparation work. Deleted/redefined model heads cannot keep
creating incidents from a cached physical model. Changes during an active
recovery retain a verified fallback hold, never an automatic policy release.
Local authoring must use the saved configuration once this protocol is active.

`recovery_preparation` and `recovery_installation.preparation` distinguish the
configured action from an installed executable route. `controller_preparations`
deduplicates requests by embodiment, immutable binding, action, structured action
parameters and installed implementation identity. These records have no incident,
failure, detector score or MCAP input. Two propositions selecting the same action
share a controller preparation. Startup reconciliation also migrates the former
incident-bound automatic requests, so an edge update needs no new profile edit.
Mode-only edits and accepted failure evidence do not rebuild controllers. Missing
execution topology produces concrete blockers. Recipe validation,
exact-content approval, workcell facts and controller ownership remain required
before actuation. The standard retreat recipe uses the action ID rather than
its display label. `rearguard profile --json` exposes the configured recovery
action and preparation independently of the approved recovery attachment.

Failure inference is suspended before recovery takes command ownership. The
worker drops queued work and results, drains its executing inference with a
bounded wait and denies takeover if it cannot quiesce. No proposition judgments
or failure-model jobs run during recovery or its handback. Observations,
recording, workcell checks and ownership/watchdog processing continue. Verified
nominal transfer resumes inference with a new temporal window containing only
post-handback observations. Recovery faults and retained holds keep it suspended.
Physical-model approvals must use a `workcell_ready` completion gate; a falling
failure probability cannot release the robot or require continued inference.

Roll out migration 0059 and the backend model-selection changes, then release
and install the edge update with `rearguard update`. Nothing in this protocol
rewrites the deployment checkout or requires a provider SDK in the client edge.

The observer publishes profile revisions as JSON `std_msgs/msg/String` on
`/rearguard/observation/s_<session-id>/profile`, reliable/transient-local depth 1,
and records them in its bag. Incoming review requests can use the existing
session `/requests` and `/responses` topics with `operation: workflow` and a
`workflow_request` containing the same versioned request envelope used by
`Store.apply`. Local CLI mutations use the same store; the observer picks up
new revisions. Configured online modes remain visible when an approved controller
bundle is missing; enforcement stays blocked. Observer `status.runtime` is the live coordinator
status. Actor names are audit labels on this trusted local interface. Remote
reviewers authenticate through Supabase, and commands remain bound to the
exact request, revision, and content hashes.

Local tests cover persistence, idempotency, conflicts, provenance, approval,
stale capture, clock epochs and runtime transitions with fake adapters. This
new segmented recording/export path still needs the Linux ROS 2 acceptance
run; no files were transferred to Linux by the agent.
