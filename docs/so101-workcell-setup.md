# SO101 workcell registration and automatic recovery provisioning

The installed SO101 driver generates controller-manager, nominal, recovery and
fallback wiring from the exact observation binding and its real bus calibration.
It exposes reserved interfaces while disarmed. Reserving an interface cannot
arm the robot or accept a recovery trajectory. The observer lease and explicit
arming service remain the motor-output boundary.

The driver writes `~/.local/state/rearguard/service/control-provisioning.json`.
The installed service reconciles that descriptor, the saved profile and the
loaded physical decision model. It compiles the packaged action and installs
per-proposition routes without creating a candidate, failure, MCAP or generation
job. Identical embodiment/action settings share one recovery artifact. Recipe
implementation hashes change with the installed native release. A route without
a compatible decision-model head remains blocked; this does not block preparing
the underlying shared controller. Online routes must all be ready before arming.

## Default: bounded measured-history recovery

A static workspace description, table URDF, MoveIt configuration and external
facts publisher are not prerequisites for this mode. The driver fetches the
SO101 package from the installed [robot-description library](../robot_descriptions/README.md)
and binds deterministic ROS interfaces using the actual bus calibration.

Without a local advanced workspace configuration, provisioning selects
`bounded_measured`. This is a separate capability from scene-checked history
recovery. The installed recipe settles the arm, selects a continuous measured approach
from up to five seconds of history within the bounded joint excursion, retreats
along it, advances a quarter second along that original approach, then performs
the existing transactional policy handback. Entry requires at least one second
of continuous recent encoder history. A gap over 100 ms cuts off older motion;
the controller never retreats across that gap.
It requires real history and a separated retreat target; a stationary-only
history cannot be reported as a successful retreat. It does not invent a
checkpoint or replay policy chunks. Each movement is limited to 0.5 rad excursion per arm joint and 30 s,
with the installed 0.25 rad/s and 0.5 rad/s² recovery operating limits, calibrated
travel, analytical trajectory checks, measured tracking and motor-owner
watchdog. The gripper stays at its measured hold position throughout motion.
History may have been recorded faster than recovery speed; the output is
retimed to the recovery envelope, and discontinuous observations are refused.

`physical_ready` means fresh measured control readiness, stopped arm motion
and no outstanding trajectory work. It does not mean that an object has been
successfully grasped or that the surroundings are clear. Telemetry explicitly
reports `workspace_collision_checked: false`, `disengaged: false` and
`payload_modelled: false`; these unknown physical facts are never forged.
A changed room, moving obstacle, contact or payload is not detected by joint
feedback alone. This mode is for supervised bounded-motion tests; contact or
collision-protected operation needs additional sensing/control capabilities.
An inadmissible path or failed tracking retains fallback hold instead of
releasing a failed recovery to the VLA.

Failure-model inference is suspended during recovery and resumes after the
controller finishes its handback. Grasp failure and slip/drop can share the
same installed action; each online trigger still needs a compatible decision
model head. Missing model coverage remains a separate arming blocker.

After the updated edge release and production pull, use the normal flow:

```bash
cd ~/rearguard-main/deployco
./start_robot.sh
# Second terminal, same directory:
./run_policy.sh --model dreamlabs
# After policy/controller readiness, with the supervisor at the robot:
./arm.sh
```

The installed driver starts disarmed. Source delivery is exclusively a
production Git pull; installed edge delivery is exclusively `rearguard update`.
No extra package download command or table registration is needed for this
bounded path. All online profile routes must be ready before arming.

## Optional: scene-checked recovery

Clients already using a scene-aware motion stack can opt into this capability.
For this path, register the robot placement, external obstacles and conservative
payload bounds. The following configuration is for this optional mode only.

Scene-checked recovery needs registration of the real workspace.
The harness cannot infer table dimensions, robot placement, external obstacles
or payload bounds from a robot name. Register those once and keep the sources
under the local Rearguard configuration directory, outside the source checkout.

`~/.config/rearguard/workcells/so101.json` references these qualified inputs:

* The robot URDF, with joint zero conventions and tool geometry checked against
  this installation, and its SHA-256.
* A frozen MoveIt parameter YAML with `rearguard_so101_planning.ros__parameters`
  (or `/**.ros__parameters`). Its `robot_description` must equal the URDF text.
  Configure an arm planning group, joint limits, semantic description and a
  planning pipeline for that exact model.
* A full ROS `moveit_msgs/PlanningScene` JSON export describing the registered
  workspace, including collision geometry, transforms, collision matrix,
  padding and conservative attached payload geometry. Export a full scene from
  the configured planner, rather than hand-authoring an incomplete message.
* The person who qualified the physical setup and the exact robot/world hashes.

The following is a schema guide with deliberately invalid empty qualification
fields. It is not a ready-to-run workspace definition:

```json
{
  "schema_version": 1,
  "robot": "so101",
  "calibration_sha256": "",
  "robot_model": {"path": "/absolute/local/path/robot.urdf"},
  "world": {"path": "/absolute/local/path/scene.json"},
  "qualification": {
    "scope": "physical_workcell",
    "reviewer": "",
    "robot_model_sha256": "",
    "world_sha256": ""
  },
  "motion_limits": {
    "velocity": [0.2, 0.2, 0.2, 0.2, 0.2],
    "acceleration": [0.4, 0.4, 0.4, 0.4, 0.4]
  },
  "workcell": {
    "schema_version": 1,
    "facts_mode": "scene_validity",
    "facts_topic": "/rearguard/so101/facts",
    "planning_scene_service": "/rearguard/so101/get_planning_scene",
    "payload_attachment_ids": ["qualified_conservative_payload"],
    "planner": {"parameters_file": "/absolute/local/path/planning.yaml", "sha256": ""}
  },
  "moveit": {
    "action": "/rearguard/so101/move_action",
    "group": "qualified_arm_group",
    "pipeline": "ompl",
    "planner": "RRTConnectkConfigDefault",
    "planning_time_s": 1.0,
    "velocity_scale": 0.2,
    "acceleration_scale": 0.2,
    "state_validity_service": "/rearguard/so101/check_state_validity"
  }
}
```

Operating limits are configuration choices that require qualification. They
cannot exceed the installed conservative bounds or calibrated joint travel.

The scene-validity provider is for collision-checked, free-space arm recovery.
It starts the installed planner with trajectory execution disabled, applies the
pinned scene, queries real state validity with measured joints and attached
payloads, and requires the live scene to match the qualified scene revision.
It derives readiness from fresh validity results, measured stopped motion,
terminal trajectory work and nominal-command ownership. A missing payload,
changed scene, old state or active goal cannot become a ready predicate.
It does not provide force-controlled contact disengagement. Workcells needing
force/contact procedures require a separately qualified facts/procedure adapter.

The upstream SO101 description is available from
[The Robot Studio](https://github.com/TheRobotStudio/SO-ARM100/tree/5f6d2b876a53a4872e405b991dd925556c9e38a4/Simulation/SO101).
Its README distinguishes calibration conventions and notes limitations in its
gripper mapping and base collision geometry. Those require physical registration
and conservative geometry appropriate to the actual tool/payload; downloading
that model alone does not qualify this workcell.

After registration, restart the disarmed robot stack to load changed physical
topology. Ordinary profile route/mode changes reconcile automatically without
editing robot source. A changed topology is never loaded into an armed or
latched controller. On first installation and subsequent edge updates, source
arrives by production pull and installed adapters by `rearguard update`.
