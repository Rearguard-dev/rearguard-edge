# Native recovery integration

SO101 now supports automatic bounded-history provisioning without a static room
model. See [SO101 setup and capability limits](so101-workcell-setup.md) and the
[versioned robot-description library](../robot_descriptions/README.md). A static
planning scene is required only by actions that claim scene-checked execution.

The ROS observer constructs `make_ros_recovery_executor`. An approved artifact
with `kind: recovery_action_library` selects the library; an existing artifact
with `ros2_policy` and no `kind` selects the legacy trajectory executor. Unknown
formats and refused library recipes fail preparation. The existing approval,
artifact integrity, controller switching and fallback boundaries remain in force.

## Binding the workcell

Each observer runs a passive control-topology monitor in its ROS domain. Every
two seconds it refreshes service/action names and types and asynchronously
queries discovered controller managers for states and claimed interfaces.
Only actual service servers count as available; the monitor's own clients
cannot keep a disappeared endpoint alive. Requests time out after two seconds,
and controller responses expire after four seconds. The session's
`control-topology.json` and `rearguard service status` expose the results.
Discovery does not rewrite a trained model's observation binding or grant
control authority. The approved recovery contract freezes a separate execution
overlay and its hash where controllers were absent from the original binding.

The approved observation binding includes `recovery_adapters`, described in
[recovery-adapters.md](recovery-adapters.md), plus `recovery_environment`:

| Field | Meaning |
| --- | --- |
| `schema_version` | `1` |
| `provider_id` | Exact configured workcell facts/client provider identity |
| `state_topic`, `request_topic`, `ack_topic` | Three distinct `std_msgs/msg/String` JSON channels under `/rearguard/` |
| `predicate_ids` | Explicitly supplied stage, physical readiness and incident rearm predicates |
| `resources` | Map from resource ID to `controller_id` and nonempty `claimed_interfaces` |
| `command_lower`, `command_upper` | Finite position command limits in the full binding's joint order and driver units |
| `max_start_delta` | Positive allowed deviation from measured nominal positions, at most `0.25` in those units |

The native channel subscribes to the binding's single `JointState` source. It
requires measured position and velocity for the controlled joints, maps the arm
subset explicitly, and supplies arm/nominal positions and velocities locally.
Messages cannot override those measurements. Missing/stale joints or moving arm
state prevent a quiescent handback. Resource ownership is queried from the actual
controller-manager list service, including claimed interfaces and competing active
controllers; a provider's ownership assertion is insufficient.

The workcell state envelope contains `provider_id`, `binding_hash`, `epoch`,
`t_ns`, `state_revision`, `scene_revision`, `quiescent`, `disengaged`,
`payload_modelled`, and `predicates`. Each predicate has boolean `observable` and
`satisfied` fields. It must describe actual measured facts and the planner's
synchronized scene, with its source ROS time and current observation epoch.
Unobservable facts stay unobservable. The channel announces `observation_context`
on the request channel once per second
(and on epoch changes), so the provider can bind facts to the current observation
epoch and binding rather than guessing them. It records receipt monotonic time
locally. Both clocks must be fresh; future samples wait for a later tick. One
causal state/ack snapshot is used for each complete recovery tick.

The native integration supplies dispatch and protocol enforcement. The workcell
provider must connect its scene, contact, payload and device-specific facts to
these channels. It must not publish unconditional readiness values. Installing
MoveIt/Nav2 message packages does not start a planning server or qualify a driver.

## Policy command gate

The SO101 runner and serial-driver arbiter implement this boundary. Installed
online deployments select it automatically for either nominal model. See the
[SO101 setup and receipt checks](../../deployco/hardware/so101_ros2/README.md#recovery-handback-client).
Edge releases package the first-party SO101 driver/recovery adapters. The edge
installer installs their ROS/Python dependencies and attaches the package to a
recognized SO101 virtualenv. Policy inference, Modal/Dream providers and their
credentials belong to DeployCo and are excluded from edge releases. The DeployCo
launcher executes its source bridge directly. Driver module overrides take
precedence after restart, while all policy launchers remain untouched.
`REARGUARD_SO101_HOME` locates a first-party runtime outside `~/rearguard-main`.
Uninstall detaches the managed driver module override without rewriting source.
Installation never arms or starts a policy. The arbiter supplies exclusive
serial ownership, measured hold and bounded five-axis recovery trajectories;
task facts and current-scene trajectory validation must still be commissioned.

## Automatic installed recovery lifecycle

The supervisor writes `service/recovery-installation.json` under the normal
Rearguard state root. It includes the active profile/domain, revision, approved
deployment identities and their shared execution overlay. It verifies artifact
hashes and current approvals; incompatible overlays, missing online deployments,
stale guidance and missing artifacts produce explicit blockers. The original
observation binding is preserved. An installation receipt is refreshed every
supervisor iteration. Missing, blocked, invalid or stale receipts do not stop
ROS bring-up: the follower continues publishing measured joints while disarmed
and reports the recovery blocker on `/so101/recovery_status`. Arming remains
blocked, and live policy startup still requires an approved installation. After
resolving the receipt, restart the disarmed robot and policy to load it. Running
instances do not adopt new controllers while moving. Selecting a proposition
online requests enforcement; it does not create its approved recovery deployment.

The release installer attaches the packaged SO101 modules through the recognized
hardware virtualenv, checks ROS imports and verifies that module resolution uses
the installed release. It does not edit the source checkout or policy launcher.
It also installs the MoveIt planning server/OMPL and Python ROS dependencies.
Restart the robot stack after updating the edge. For a qualified installation,
the normal `start_robot.sh` and `run_policy.sh --model ...` commands require no
recovery flags. A manually supplied file cannot replace the installed topology,
strip its watchdog or activate a draft. Default DeployCo live runs refuse shadow
operation; `--allow-shadow` explicitly permits a detection-only trial and cannot
disable an installed online recovery.

The actual observer publishes `/rearguard/enforcement/lease` after each critic
tick. It binds profile, observation/execution hashes, all online deployments,
observer identity and source ROS time. A ready lease requires fresh observation
and workcell state and successfully activated critic/controller routes. Separate
`entry_ready` requires controller entry readiness, including the measured history
window, before arming. Waiting to rearm a completed incident does not revoke
otherwise valid nominal authority.

The serial writer checks both source and receipt freshness (750 ms). Missing or
not-ready leases stop policy/trajectory output, clear cached targets and latch a
verified measured fallback hold. A second observer identity also invalidates the
lease. A new heartbeat or hardware enable call cannot release retained fallback
authority. Bus faults continue to disarm through the existing driver path. This
watchdog is independent of the nominal policy process; it is not an OS hard
realtime scheduling guarantee or a substitute for a physical emergency stop.

Managed SO101 deployments must include `calibration_sha256` in the approved
`recovery_environment`. The driver compares this against its loaded canonical
encoder calibration and rejects command bounds exceeding calibrated travel.
No calibration or servo register is rewritten. To preserve trained critic inputs,
the arbiter publishes acknowledged motor targets onto the original action
observation topic. It does not consume that topic as a motor-command input;
managed nominal output uses the separately gated, epoch-tagged topic.

## Installed workcell adapter

An approved SO101 environment may include this additional configuration:

```json
"workcell": {
  "schema_version": 1,
  "facts_topic": "/rearguard/workcell/qualified_facts",
  "planning_scene_service": "/rearguard/workcell/get_planning_scene",
  "planner": {
    "parameters_file": "/absolute/path/to/qualified-moveit.yaml",
    "sha256": "<digest of the reviewed parameter artifact>"
  }
}
```

These are schema examples, not a commissioned robot description or scene. The
driver automatically hosts the workcell adapter on a separate ROS executor.
With `planner` present it starts the installed MoveIt server using the pinned
parameter file, forcing trajectory execution and controller management off. If
the server already belongs to the client's ROS stack, omit `planner` and use its
actual scene service. Recovery motion still runs only through the bound serial
controller's `FollowJointTrajectory` action.

The workcell adapter combines measured joint position/velocity, the live
`GetPlanningScene` response, observation context and qualified physical facts.
It fingerprints collision geometry, attachments, fixed transforms, collision
permissions and padding, excluding changing joint coordinates and timestamps.
It publishes context on `facts_topic + "/context"` with the current epoch and
scene digest. The qualified facts producer must publish the exact identity,
epoch, source `t_ns`, stable physical `state_revision`, matching `scene_revision`,
`disengaged`, `payload_modelled` and all configured predicate observations.
It must update the physical revision when recovery-relevant facts change.

Source and receipt freshness for scene, joint and fact samples are bounded to
100 ms. Missing measurements, duplicate/replayed facts, changed scenes, invalid
coordinates or unknown epochs prevent state publication. Measured motion clears
completion/readiness satisfaction. Unknown physical predicates remain unknown.
The native executor still checks stage completion, the critic exit gate, physical
readiness stability, fresh policy acknowledgement and verified controller
transfer. The adapter does not invent a contact sensor, an attached payload or
task-relative readiness from a successful trajectory.

A fresh edge installation supplies these software components automatically. The
workcell's robot/planner description, sensor facts and recovery envelope require
commissioning once for that installation and revalidation after relevant changes.
The existing workflow then validates, approves and installs the exact recipe and
physical-critic reference against the released executable. Saved recovery
guidance alone does not grant actuator authority. `rearguard service status`
exposes `recovery_installation` and `recovery_runtime` with their concrete
blockers and active route receipts.

The automatic SO101 provisioning and first-time physical registration are
described in [so101-workcell-setup.md](so101-workcell-setup.md). The installed
service now compiles supported configured actions and installs routes directly
from a qualified workcell and the selected model; incident-review records are
not prerequisites. Legacy incident/generated bundles remain separately supported.

[recovery_client.hpp](../include/harness/recovery_client.hpp) provides the policy
side gate, included in the release's public headers. Embed it at the sole nominal
command output, after any policy action queue. Every in-flight policy result
carries the `command_epoch()` captured when that computation began.

1. On a new `prepare` request, `handle()` drops its pending command, blocks output,
   changes the command epoch and returns true. Cancel pending policy work, reset
   its execution context and reobserve the reported post-recovery state.
2. Supply the first new candidate with `stage(epoch, command, observation_ns)`.
   It rejects results from old epochs or observations before preparation. Publish
   `acknowledgement(now_ns, physical_epoch)` on `ack_topic`; keep acknowledgements
   fresh while waiting. The native side checks the exact transaction, current
   physical revision, joint count, finite values, limits and start compatibility.
   Before staging, the workcell integration must also clear/prepare the inactive
   nominal controller's internal command cache. Its activation must retain a
   measured hold or the prepared candidate until the gate opens. The policy gate
   cannot clear a downstream controller's private queue; a controller that replays
   an old setpoint on activation is not qualified for this handback protocol.
3. `commit` retains the candidate behind the gate. It does not allow output.
4. Only `authority_transferred`, sent after the coordinator confirms nominal
   ownership, releases that candidate through `take()`. Old policy generations
   remain invalid; duplicate transfers cannot replay the first command.
5. `cancel` drops pending work and leaves the gate blocked. Neither a timeout nor
   a late transfer acknowledgement reopens it. Operator intervention is required.

Protocol messages carry `schema_version: 1`, `binding_hash`, `kind`, and the exact
`transaction` received during preparation. The transaction contains episode,
deployment and approval identities, physical state revision, observation epoch,
preparation time, transaction ID and new command epoch. Missing protocol consumers
or acknowledgements prevent automatic handback. An unmodified policy publishing
around this gate is not a qualified integration.

## Qualified contact exit

`unload_disengage` uses `qualified_contact_exit_v1`, with parameters `procedure`,
`max_force_n`, and `max_distance_m`. `recovery_adapters.contact` names its arm
resource and maps procedure names to an exact `implementation_hash`, qualified
force/travel limits, and `timeout_s`. Native recipe limits cannot exceed them.

The provider advertises the exact procedure hashes in `contact_capabilities` and
fresh `contact_feedback: {t_ns, force_n}` before dispatch. Native code sends
`execute_contact_exit` with a unique operation ID, epoch, hash, bounds and timeout.
The provider executes its qualified force/contact-controlled procedure. This
message is not a generic MoveIt trajectory or a task retry.

While running, it publishes fresh force feedback and `contact_exit` containing
`request_id`, `t_ns`, `phase`, `force_n`, and `distance_m`. Completion additionally
requires `disengaged`, `settled`, `no_late_work`, and measured quiescence. Excess
force/travel, stale feedback, lost ownership or timeout prevents progression and
requests cancellation. A cancel request alone does not establish terminal state;
unacknowledged or late work keeps the hold unconfirmed. The provider must enforce
its own local force and timeout watchdog independently of observer communication.

## Binding an approved physical critic

Client learning publishes a shadow model. To use its judgments for enforcement,
the existing approved recovery bundle must include a `critic_model` JSON artifact:

```json
{
  "schema_version": 1,
  "kind": "physical_critic_reference",
  "model_id": "<selected immutable model>",
  "profile_id": "<this profile>",
  "binding_hash": "<approved binding digest>",
  "manifest_sha256": "<cached manifest file digest>",
  "proposition_id": "manipulation.grasp_not_established",
  "proposition_hash": "<digest of the exact model proposition object>",
  "exit_gate": {
    "kind": "workcell_ready",
    "predicate_id": "physical_ready",
    "proposition_id": "manipulation.grasp_not_established",
    "query_id": "<approved physical-readiness query>",
    "recovery_id": "<approved recovery>",
    "threshold": 0.9,
    "max_age_ms": 250,
    "persistence_ms": 500
  }
}
```

The threshold/timings above illustrate the schema, not validated settings. The
reference's exit gate must equal the approved runtime contract's exit gate.
Entry `evidence_class` must equal the exact proposition ID, with an explicitly
validated `confidence_min`. Runtime injects installed deployment/approval identity
only after verifying the bundle; profile selection cannot inject that authority.
The adapter rechecks model files, manifest, binding, profile and proposition.
Failed activation or deactivation clears this authorization.

Failure decision inference is quiesced before takeover and remains suspended
until the controller verifies transfer back to nominal control. The worker
discards queued work and all old results; an inference still executing must
drain before any recovery command can start. Workcell completion and stable
physical readiness replace the former `proposition_clear` gate. Existing
physical approvals using that old gate require revalidation with an independent
measured completion predicate; they are not silently reinterpreted. After
handback, temporal model state resets and accepts only new observations.
Retained fallback holds keep inference suspended. Recording and watchdogs
continue throughout the episode.

Background model delivery is deferred while an approved recovery is installed,
enforcement is armed, or recovery/fallback authority is retained. The supervisor
requires a current profile-revision runtime receipt before restarting the observer;
an old pre-deactivation status cannot authorize a model switch. Status reports the
desired generation separately from the running generation and exposes
`update_deferred` while waiting. This does not delay evidence uploads or training.

Enforcement reads the latest causal judgment independently of incident rising
edges. The clear judgment is `1 - failure_score`; it is an uncalibrated model
score, and remains separate from measured physical/client readiness. It does not
judge task success. Motion completion and a cleared critic cannot bypass the
physical readiness, command gate and verified ownership transfer.

Use `rearguard workflow recovery-capabilities --store <profile-store>` to inspect
implementation identities derived from the installed executable. Releasing a new
binary changes these identities and requires matching recipe validation. Never
copy the synthetic limits/checkpoints from unit tests into a hardware binding.

## Validation and deployment

The software tests use mock controller services, workcell facts and policy output.
They verify the observer factory, causal snapshots, ownership queries, stage
execution and gated handback without a physical robot. The actual driver,
provider, policy gate, planner scene and contact procedure still require
configuration and commissioning for the chosen workcell. Model training alone
does not provide that evidence or silently activate a recovery.

All code changes ship through the normal edge release. The operator publishes
and installs that release; no direct laptop deployment is required.

## Recipe release rollout

The release packages `recovery_client.hpp` and checks all six installed adapter
capabilities (the five actions include two retreat transports). These hashes
derive from the packaged executable; rebuild recipe validation and approval
against the installed release rather than reusing hashes from a development build.
The packaged runtime contract lists the five action identities and the mandatory handback
protocol. Neither the manifest nor capability discovery grants workcell authority.

Apply migration `0051_recovery_recipe_requests.sql` and deploy the matching backend
before queueing cloud recipe requests. Use the
[direct recipe submission flow](../observation/WORKFLOW.md#submit-a-library-recipe-without-generation)
to import, validate, review and install the exact composition.

After the normal in-place `rearguard update --version VERSION`, inspect
`rearguard service status`, `rearguard workflow show --store STORE`, and
`rearguard observe status --session SESSION`. Confirm the actual running model
identity against its immutable manifest and the separately approved
`physical_critic_reference`, then confirm the current observer's activation
receipt for the installed deployment and profile revision. A selected model,
download receipt, installed bundle or prior observer status cannot substitute for
these runtime checks. An update deferred by retained authority must complete
through the existing deactivation and fresh-receipt lifecycle.

Only run live recovery after the exact workcell provider, command gate,
controller topology and action procedures have been commissioned. Record stage
completion, physical readiness, matching client acknowledgement and verified
authority handback separately. For `halt_until_operator`, verify the held or
unconfirmed-hold outcome and absence of automatic handback instead.

Validation on 3 December 2026: a fresh native macOS build passed all 22 CTest
suites, including recipe submission/rejection and recovery regressions. Backend
checks passed 22 tests plus two subtests; the isolated PostgreSQL migration test
passed. Local installation verified the policy gate header and action catalog.
The updated ROS release workflow was parsed but not executed here. No release,
hosted migration, edge receipt or physical commissioning result is claimed.

## Online and shadow propositions

Profile configuration stores `execution_mode: online | shadow` on each failure
and recovery pair. Setup offers the choice alongside recovery assignment; the
configured pairs list allows later changes. New pairs default to shadow.
Migration 0055 installs these choices as `proposition_modes` through the existing
revisioned edge queue, after the device advertises the capability. Saved changes
take effect when the edge applies and acknowledges them, including offline edits
that arrive on reconnect.

Online automatically activates every installed, approved recovery route. The
canonical `installed_deployments` snapshot maps each proposition ID to its exact
deployment. Installing another proposition preserves existing routes; redeploying
a proposition replaces only that route and atomically attaches the approved
bundle. `installed_deployment` remains the latest-installation alias for older
readers. Legacy snapshots resolve their existing installation into one route.

The physical critic retains authorization per deployment and exposes the current
judgment for each proposition independently. `ProfileRuntime` preloads a separate
executor for every online route, then dispatches on fresh critic ticks when the
probability is **strictly greater than 0.90** and meets the approved contract's
threshold if stricter. Exactly 0.90, missing/stale evidence, nonfinite values and
unvalidated or mismatched deployments cannot trigger recovery. Incident review
and MCAP export never gate execution. The existing model, binding, approval,
readiness, authority, timeout and exit checks still apply. A configured action
alone does not supply a trained detector or executable recovery bundle.

Simultaneous eligible propositions are ordered by highest current probability,
then proposition ID for ties. One executor owns robot commands at a time.
Remaining matches wait while they stay valid, and are reconsidered after verified
handback. Cleared or stale matches expire. Persistent positives fire once until
a valid below-threshold judgment rearms that proposition; unknown evidence cannot
rearm a completed episode. A held/faulted recovery prevents dispatch to another
route. This is serialized robot command ownership, with all propositions monitored
and all online executors installed concurrently.

Preparation and artifact verification run when routes change, before dispatch;
the next fresh observer tick supplies the decision after setup. Transient route
setup failures retry at most once per second without disabling healthy routes.
The ROS observer is the non-realtime worker used by the existing integration;
this does not claim hard realtime controller-loop scheduling or a measured
worst-case latency. Physical commissioning and ROS integration validation remain
required before live operation.

Shadow continues detection, evidence capture, incident synchronization and later
false-positive correction without initiating recovery or acquiring authority.
Switching a running recovery to shadow holds through the existing fallback path;
it does not return control to the policy. Manual profile-runtime deactivation
stays disabled until explicit reactivation. A confirmed or unconfirmed hold remains
visible as retained authority. Legacy deployments without authored mode settings
resolve as online; configured propositions without a mode resolve to shadow when
migration 0055 delivers the saved choices.

Detection records retain the mode at capture time. Later verification and
false-positive correction remain retrospective and feed the existing client
training, evaluation and deployment process independently of execution mode.
