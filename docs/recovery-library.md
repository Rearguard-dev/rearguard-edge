# Recovery library: native executor and handback contract

Updated: 22 November 2026.

This is the first implementation layer of
[the recovery library strategy](../../strategy/recovery-action-library_v2.md).
It adds the portable recipe compiler/executor and integrates asynchronous handback
preparation into the existing runtime and authority coordinator. Concrete
MoveIt/Nav2/gripper dispatch and an opt-in ROS action transport are now implemented;
see [adapter development and tests](recovery-adapters.md). The live observer
selects the library for explicit library artifacts and the trajectory executor
for legacy policies. The native ROS environment and policy-agnostic command gate are
described in [recovery-integration.md](recovery-integration.md). Exact workcell
bindings, validation and commissioning remain required before enforcement.

## Existing components

Critic inference, proposition compilation, model cache, exit scoring, recording,
upload and execution sampling keep their existing contracts. The only critic
source edits make existing numeric conversions explicit for the strict native
build; float subtraction still happens before conversion to double.

`Runtime` continues to validate the installed deployment, artifact hashes,
approved proposition attachment and binding. It still requires both action
completion and the existing critic exit gate before preparing handback. The new
executor does not replace the critic exit gate with a successful motion result.

Existing `ControllerAdapter` implementations inherit no-op observation and
immediate handback preparation hooks and retain their existing `resume()` checks.
The library executor overrides these hooks and refuses `resume()` until physical
and client readiness have passed. Thus existing deployments retain their current
behavior; the stronger protocol applies when using the library executor.

The store uses the `recovery_model` artifact slot for JSON recipes. The
`request_recipe` operation creates an immutable request from an accepted failure
with an explicit proposition. It bypasses generation and demonstration artifacts;
`submit_bundle` compiles the recipe and verifies the validation report before
the existing exact-hash approval and deployment lifecycle. See
[the recipe workflow](../observation/WORKFLOW.md#submit-a-library-recipe-without-generation).
The cloud command queue requires migration `0051_recovery_recipe_requests.sql`.

For an observation-only profile, the `request_recipe` payload can additionally
carry `execution_binding` and `execution_binding_hash`. The overlay has
`schema_version: 1` and supplies the controller manager, nominal/recovery/fallback
controllers, recovery adapters and recovery environment. Its hash uses the same
canonical JSON SHA-256 as other workflow identities. It cannot replace topics,
joint order, clock or any other model inputs, or conflict with existing control
fields. The request freezes the overlay and its hash. The submitted bundle's
contract must carry those exact values; the validation report binds the complete
contract hash. The original observation binding and trained model identity stay
unchanged. Exported `execution-binding.json` is a configuration candidate with
status `awaiting_validation`; exporting it does not activate recovery.

## Recipe compilation

For `retreat_checkpoint`, the default template exported by `workflow
recipe-request` now uses measured history instead of named poses. At recovery
entry it freezes the receipt-clock reference and the preceding five seconds of
arm measurements. A settling hold does not move that reference. The arm retraces
the retained approach backwards, then re-aligns by following the first half
second of that approach forward. This is an approach-direction alignment;
object-relative pose correction remains the nominal policy's task after fresh
observations and gated handback. Gripper commands are never inverted.

The two installed capabilities are `measured_history_retreat_v1` and
`measured_history_realign_v1`. Named MoveIt/Nav2 checkpoints remain supported for
existing recipes. Automatic history recipes need no `arm.checkpoints` map.
They require the bound MoveIt `state_validity_service` to check the entire
proposed trajectory before dispatch, alongside existing arm limits, ownership,
payload/disengagement facts and client handback. No scene validation service or
an incomplete/gapped history blocks execution rather than choosing an invented
pose. Changes in clock epoch, measured start, scene, ownership or fresh physical
facts invalidate the frozen path. Measurements and validation are bounded; the
path is retimed to the arm's velocity/acceleration limits and checked at dense
waypoints. Sampled collision checks do not prove continuous clearance or
workcell commissioning.

`automatic_history_retreat_recipe()` supplies the timed hold, automatic retreat,
automatic alignment and physical/client handback template. Exporting this
template grants no execution approval. With an observation-only binding,
`recipe-request` instead exports a machine-readable integration status that
explicitly states `named_checkpoint_required: false`.

`compile_recovery_recipe()` accepts schema version 1 and kind
`recovery_action_library`. It validates exact binding and controller identities,
unique stage IDs, allowlisted action names, implementation SHA-256 syntax, finite
positive deadlines, maximum stage count, bounded observation age and stability,
and a total duration budget within the approved runtime contract. Unknown fields
at recipe, stage or handback level are rejected. The runtime contract must specify
`retry_budget: 0`; the first library version has no implicit recipe retries.

Each stage has a typed action plus a capability-specific parameter object:

| Action name | Required integration responsibility |
| --- | --- |
| `pause_reobserve` | Preserve the approved hold/tool state and refresh observations. |
| `retreat_checkpoint` | Checkpoint motion primitive within the halt, retreat and re-align recipe; establish disengagement before free-space motion. |
| `realign_checkpoint` | Separate qualified MoveIt/Nav2 motion to an approved corrected approach target; verify measured position and orientation before handback. |
| `reset_end_effector` | Execute an explicit supported operation with payload/support requirements and device acknowledgement. |
| `unload_disengage` | Execute a qualified contact exit using the required feedback and bounded robot/tool controls. |

Every stage also supplies `id`, `capability`, `implementation_hash`,
`entry_predicate`, `completion_predicate` and `timeout_ms`.
The top-level manifest supplies `id`, `version`, `binding_hash`, `controller_id`,
`rearm_predicate`, `stages` and `handback`. `handback` supplies
`readiness_predicate`, `max_age_ms`, `stability_ms` and `timeout_ms`.

The bound `RecoveryLibraryPort::configure()` must additionally validate every
capability, implementation digest, resource, parameter, frame/checkpoint,
predicate and client protocol. The generic compiler cannot infer device limits
or whether a connector can be withdrawn. An unsupported configuration must fail
before activation; it must never map to a generic trajectory or tool reset.
Physical commissioning and exact approved validation evidence remain deployment
requirements, not conclusions of schema validation.

## Execution under one authority acquisition

Construct `LibraryRecoveryController(port)`, wrap it in
`SwitchingRecoveryController(authority, executor)`, then pass that controller to
`Runtime`. `Runtime` supplies observation ticks and creates a unique recovery
episode on each approved trigger. Port methods execute on the observer worker;
asynchronous robot/client work belongs on the integration's own bounded worker.
They must enqueue/poll rather than block the realtime controller loop.

The coordinator acquires authority once. Each stage must pass fresh entry
evidence before starting. A lower-level success also needs fresh measured
completion evidence from the same clock epoch and no earlier than stage start.
Only then can the next stage start. A failed stage, unknown result, timeout or
clock reset cannot skip a stage or start a task retry.

The executor returns action success after every stage completes. This result
does not release authority. Runtime keeps polling the coordinator, including
after action success, so ownership loss during the exit/readiness wait is still
detected.

One execution is allowed until the configured rearm predicate has been observed
after confirmed handback for the configured stability interval. The integration
must define that predicate as an incident-cleared condition; it cannot simply
reuse a transient disappearance of the failure score. New recipe execution also
requires a new approved runtime trigger. This is not a persistent incident ledger
across process restart or explicit deployment reactivation; that lifecycle remains
to be implemented before claiming restart-resistant incident budgets.

## Readiness while the VLA remains locked

`prepare_handback()` returns `pending`, `ready` or `failed`. Pending leaves Runtime
recovering and the VLA excluded, under both recipe and runtime deadlines. There
is no blocking wait for the client.

Physical readiness requires fresh, observable, satisfied evidence from the
current epoch, no earlier than recipe completion, and a nonempty state revision.
It must remain stable for the configured interval. `quiescent()` additionally
asserts terminal/acknowledged-cancelled recovery goals and the required tool state
with no late recovery work. The named physical predicate must cover the approved
payload/support, engagement, device, clearance, velocity and reentry constraints.
Unknown evidence fails readiness. State revision changes restart stability.

After physical readiness, the executor generates a transaction containing:

- Episode, deployment and deployment content hash, plus runtime failure context.
- Unique transaction ID and command generation/epoch.
- Current state revision and observation clock epoch.
- `prepared_after_ns` in receipt ROS time.

`prepare_client(transaction, report)` must invalidate old nominal action chunks
and request policy preparation from fresh post-recovery state while actuation
remains excluded. A client acknowledgement has this envelope:

```json
{
  "transaction": {"...": "the exact complete supplied transaction"},
  "ready": true,
  "command": [0.1, 0.2]
}
```

The shown transaction is illustrative; the actual object must be echoed exactly.
The command is a finite, nonempty numeric vector in the adapter's declared
command contract. `validate_candidate()` must additionally verify units,
dimensions, bounds, current-state compatibility and generation identity. The
adapter must establish that the client generated this candidate from the
requested post-recovery state; receiving a command later is insufficient.
The acknowledgement is a trusted client-adapter result, not an unauthenticated
public ROS topic accepted by the generic executor.

Wrong-episode, stale-generation and mismatching state acknowledgements cannot
prepare handback. Missing client responses time out. Lost physical readiness
invalidates the transaction. A changed state requires stability and a new
transaction/command; the prior acknowledgement is insufficient.

`resume()` rechecks physical evidence, stability, quiescence and state revision,
then asks `commit_candidate()` to stage the accepted command behind the gate.
This method must neither release VLA exclusion nor publish around the gate.
The coordinator rechecks recovery ownership, performs the existing authority
release and verifies nominal ownership. Only then does `handback_confirmed()`
mark the executor's report as confirmed. The integration must ensure the staged
candidate is the command available at transfer and late recovery commands cannot
actuate. Multi-resource tool ownership and watchdog response require ROS testing.

On fallback, the coordinator attempts executor cancellation and authority hold,
including when cancellation throws or returns false. It reports confirmed hold
only if both acknowledge. Failed or partial release must enter this path; it
cannot be recorded as successful handback. The existing legacy trajectory
adapter's cancellation behavior is unchanged and is not upgraded to an
acknowledged multi-resource cancellation protocol by this change.

## Reporting and remaining integration

Executor telemetry records recipe identity/hash, stage outcomes, physical/client
readiness, handback transaction, optional measured tool/contact/payload context,
and confirmed authority handback. Runtime includes it in snapshots and the
existing enforcement outbox. Task outcome remains `unknown`; the client VLA owns
the next insertion, grasp or fastening attempt.

Before enabling this library in the live ROS observer:

1. Configure and qualify the native environment with the selected workcell's
   scene, payload and physical predicates, plus supported MoveIt/Nav2/tool/contact
   capabilities.
2. Connect the packaged policy gate at the sole nominal output, including policy
   queue invalidation/reset and ownership of independently active tools. Bind
   implementation versions and resource claims to the approved configuration.
3. Submit and review the exact recipe/model reference through the store
   approval flow. Executor selection is explicit; a refused library recipe never
   falls back to a legacy generated policy.
4. Run ROS fault integration, simulation and physical commissioning. Validate
   cancellation, late callbacks, partial switches, process death, watchdogs and
   the actual command available at authority transfer.

The native tests cover the portable executor/coordinator and Runtime readiness
wait, alongside the existing critic, sampling, recording/upload and workflow
regressions. They do not demonstrate live MoveIt/Nav2 execution, physical contact
recovery or a commissioned client VLA handshake.

Validation on 22 November 2026: a fresh macOS build with ROS 2, ONNX and TensorRT
disabled passed all 17 native CTest tests, including 189 recovery-library checks.
The recording/upload HTTP test required localhost socket permission outside the
sandbox. The build used the repository's normal warning-as-error settings.

## Explicit operator halt (28 November 2026)

The fifth action, `halt_until_operator`, is allowed only as the final stage. Its
entry and measured completion checks remain bounded. Once those pass, the
executor returns `operator_halt`, never ordinary success. Runtime invokes the
coordinator's robot-specific hold and records either `held` or
`fault_unconfirmed_hold`; it does not evaluate automatic handback for this result.
Neither elapsed time nor a later cleared critic signal releases this latch.
The concrete adapter capability is `operator_halt_v1` with empty parameters and
requires the bound environment's quiescent hold. This does not implement a remote
operator-release protocol or replace the independent robot watchdog.

Profile authoring exposes all five action identities as drafts. Selecting one
is not recipe compilation or activation. Existing exact binding, validation,
approval and commissioning requirements still apply, including to operator halt.

## Retreat and realign

The authoring action `retreat_checkpoint` is displayed as **Retreat and realign**. Newly authored recipes opt into this behavior with the top-level
`recovery_action: retreat_checkpoint` field. The compiler requires this order:

1. `pause_reobserve` using `pause_condition_v1`, empty parameters, and a positive
   `minimum_duration_ms` (at most 60000 and strictly below stage `timeout_ms`).
   The adapter establishes quiescent hold before the delay begins. It retains
   payload/tool state. The executor polls the hold throughout the delay and
   requires fresh measured completion evidence afterward.
2. Optional qualified `unload_disengage` stages for constrained contact.
3. One `retreat_checkpoint` stage with a qualified MoveIt or Nav2 checkpoint.
4. One or more separate `realign_checkpoint` stages with qualified MoveIt or Nav2
   targets and measured alignment predicates.

For example, the stage-specific parts of an approved recipe can be:

| Stage | Action | Capability | Parameters | Additional field | Measured completion |
| --- | --- | --- | --- | --- | --- |
| halt | `pause_reobserve` | `pause_condition_v1` | `{}` | `minimum_duration_ms: 2000` | `stopped_and_retained` |
| retreat | `retreat_checkpoint` | `moveit_joint_checkpoint_v1` | `{"checkpoint":"pre_approach"}` | | `checkpoint_reached` |
| align | `realign_checkpoint` | `moveit_joint_checkpoint_v1` | `{"checkpoint":"corrected_approach"}` | | `approach_pose_and_angle_valid` |

Two seconds is illustrative, not a robot default. Each stage still requires its
own ID, implementation hash, entry predicate and timeout. Delay is included in
its stage budget. Use `nav2_pose_checkpoint_v1` for an explicitly bound base pose,
or multiple alignment stages for separately owned base and arm resources.

Re-alignment is an explicit module, not an inference from checkpoint arrival.
The current native adapters support approved joint-vector or base-pose targets.
The workcell provider must reobserve the task geometry, synchronize scene/payload
state, and supply predicates covering relative position, orientation/angle of
attack, uncertainty, clearance and stopped velocity. A static target is qualified
only while those observations establish its validity. Dynamic visual alignment
needs a separately implemented and qualified capability; the native adapter does
not synthesize a corrected target from images or mutate an approved checkpoint.
Unknown alignment or a stale target prevents completion and automatic resume.

The existing critic exit gate, stable physical readiness, nominal queue
invalidation, fresh candidate acknowledgement and confirmed authority transfer
remain mandatory. The client continues from the corrected state. No task retry
is dispatched by the recovery executor. Failure or timeout follows the existing
hold/fallback path. Existing unmarked approved recipes retain their old primitive
semantics; rename alone does not upgrade a deployed artifact. Adoption requires a
new exact-hash recipe validation, approval and workcell commissioning.
