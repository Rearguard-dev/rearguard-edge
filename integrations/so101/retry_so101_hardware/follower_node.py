from __future__ import annotations

import math
import json
import hashlib
import time
import os
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64MultiArray, String
from std_srvs.srv import SetBool, Trigger

from .units import JOINT_ORDER, lerobot_to_radians, radians_to_lerobot
from .recovery_authority import SerialRecoveryAuthority, protocol_json
from .installed_recovery import installed_snapshot, verify_calibration, EnforcementLease, LEASE_TOPIC, installation_path


class FollowerNode(Node):
    """Single-owner serial bridge for the physical SO-101 follower."""

    def __init__(self) -> None:
        super().__init__("so101_follower")
        try:
            self._configure()
        except BaseException:
            self.destroy_node()
            raise

    def _configure(self) -> None:
        self.declare_parameter("port", "")
        self.declare_parameter("robot_id", "retry_so101_follower")
        self.declare_parameter("calibration_dir", "")
        self.declare_parameter("publish_rate", 30.0)
        self.declare_parameter("command_timeout", 0.25)
        self.declare_parameter("healthy_reads_before_arm", 150)
        self.declare_parameter("position_p_coefficient", 32)
        self.declare_parameter("num_read_retries", 5)
        self.declare_parameter("recovery_binding_path", "")
        self.recovery_authority = None
        self.recovery_action_server = None
        self.enforcement_lease = None
        self.workcell_provider = None
        self.action_observation_pub = None
        source_hash = hashlib.sha256()
        for name in ('follower_node.py','recovery_authority.py','execution_binding.py','recovery_trajectory.py','recovery_action_server.py','units.py','installed_recovery.py','workcell_provider.py','workcell_state.py','planning_runtime.py','provisioning.py','bounded_workcell.py'):
            source_hash.update(name.encode());source_hash.update(Path(__file__).with_name(name).read_bytes())
        self.driver_source_hash = source_hash.hexdigest()
        recovery_path = self.get_parameter('recovery_binding_path').value
        recovery_snapshot = self._load_recovery_snapshot(recovery_path)

        port = self.get_parameter("port").value
        if not port:
            raise RuntimeError("parameter 'port' is required")

        # Import late so unit tests and ROS graph tooling need not import the
        # Feetech SDK merely to inspect this package.
        self.get_logger().info("Initializing SO101 motor driver; command gate remains DISARMED.")
        from lerobot.robots.so_follower.config_so_follower import SO101FollowerConfig
        from lerobot.robots.so_follower.so_follower import SO101Follower

        calibration_dir = self.get_parameter("calibration_dir").value
        position_p_coefficient = int(
            self.get_parameter("position_p_coefficient").value
        )
        num_read_retries = int(self.get_parameter("num_read_retries").value)
        if not 0 <= position_p_coefficient <= 254:
            raise RuntimeError("position_p_coefficient must be between 0 and 254")
        if num_read_retries < 1:
            raise RuntimeError("num_read_retries must be at least 1")
        config = SO101FollowerConfig(
            port=port,
            id=self.get_parameter("robot_id").value,
            calibration_dir=Path(calibration_dir) if calibration_dir else None,
            use_degrees=True,
            disable_torque_on_disconnect=True,
            position_p_coefficient=position_p_coefficient,
            num_read_retries=num_read_retries,
        )
        self.robot = SO101Follower(config)
        # Never start an interactive calibration inside a launch. Missing
        # calibration is an explicit bring-up error handled by 03_calibrate.sh.
        self.get_logger().info(f"Connecting to SO101 motor bus on {port}; command gate remains DISARMED.")
        self.robot.connect(calibrate=False)
        self.get_logger().info("SO101 motor bus connected; checking calibration and preparing recovery interfaces.")
        if not self.robot.is_calibrated:
            self.robot.disconnect()
            raise RuntimeError(
                f"no valid calibration for follower id {config.id!r}; run 03_calibrate.sh follower"
            )
        calibration = {name:{field:getattr(self.robot.bus.calibration[name],field)
            for field in ('id','drive_mode','homing_offset','range_min','range_max')} for name in JOINT_ORDER}
        self.recovery_calibration = calibration
        # A valid shadow receipt deliberately has no recovery snapshot.
        # Bootstrap only when loading recovery failed and arming is already blocked.
        if recovery_snapshot is None and self.recovery_setup_error is not None:
            try:
                receipt = json.loads(installation_path().read_text())
                if receipt.get('domain_id') != int(os.environ.get('ROS_DOMAIN_ID','0')):
                    raise ValueError('bootstrap ROS domain differs')
                if not 0 <= time.time_ns()-receipt['updated_wall_ns'] <= 10_000_000_000:
                    raise ValueError('bootstrap profile receipt is stale')
                from .provisioning import provision, publish_provisioning
                prepared = provision(receipt,calibration)
                publish_provisioning(prepared)
                recovery_snapshot = prepared['snapshot']
            except (OSError,ValueError,KeyError,TypeError) as error:
                self.get_logger().warning('recovery bootstrap pending: '+str(error))
        if recovery_snapshot is not None:
            try:
                verify_calibration(recovery_snapshot,calibration)
            except Exception:
                self.robot.disconnect()
                raise
            from controller_manager_msgs.msg import ControllerState
            from controller_manager_msgs.srv import ListControllers, SwitchController
            self.controller_state_type = ControllerState
            self.list_controllers_type, self.switch_controller_type = ListControllers, SwitchController
            self.recovery_authority = SerialRecoveryAuthority(recovery_snapshot,float(self.get_parameter('command_timeout').value))
            self.enforcement_lease = EnforcementLease(recovery_snapshot)
        self.recovery_snapshot = recovery_snapshot

        self.armed = False
        self.healthy = False
        self.consecutive_read_successes = 0
        self.healthy_reads_before_arm = int(
            self.get_parameter("healthy_reads_before_arm").value
        )
        self.latest_command: list[float] | None = None
        self.latest_command_at = 0.0
        self.last_state: list[float] | None = None
        self.last_state_at = 0.0
        self.last_velocity: list[float] = []
        self.hold_target = None
        self.first_handback_command = False
        self.last_handback_command_ns = None
        self.last_handback_transaction = None
        self.timeout_warned = False
        self.command_timeout = float(self.get_parameter("command_timeout").value)
        self.commands_received = 0
        self.commands_applied = 0
        self.last_requested_action = None
        self.last_sent_action = None
        self.last_action_wall_ns = None

        self.state_pub = self.create_publisher(JointState, "/joint_states", 10)
        gate_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.armed_pub = self.create_publisher(Bool, "/so101/armed", gate_qos)
        self.health_pub = self.create_publisher(Bool, "/so101/healthy", gate_qos)
        self.create_subscription(
            Float64MultiArray,
            self.recovery_authority.command_topic if self.recovery_authority else '/arm_controller/commands',
            self._on_command, 10
        )
        self.recovery_status_pub = self.create_publisher(String, '/so101/recovery_status', gate_qos)
        if self.recovery_authority:
            action_topics = [t['name'] for t in recovery_snapshot['binding'].get('topics',[])
                             if t.get('role') == 'action']
            if len(action_topics) > 1:
                raise ValueError('one original action observation source required')
            if action_topics and action_topics[0] != self.recovery_authority.command_topic:
                # Preserve the trained critic's immutable action input. This
                # topic has no motor subscriber in managed arbitration mode.
                self.action_observation_pub = self.create_publisher(Float64MultiArray,action_topics[0],10)
            self.create_service(self.list_controllers_type, '/' + self.recovery_authority.manager + '/list_controllers',
                                self._list_controllers)
            self.create_service(self.switch_controller_type, '/' + self.recovery_authority.manager + '/switch_controller',
                                self._switch_controller)
            self.create_subscription(String, self.recovery_authority.request_topic,
                                     self._on_recovery_request, 10)
            from .recovery_action_server import SerialRecoveryActionServer
            self.recovery_action_server = SerialRecoveryActionServer(self,recovery_snapshot)
            if self.enforcement_lease is not None:
                self.create_subscription(String,LEASE_TOPIC,self._on_enforcement_lease,1)
            from .execution_binding import resolve_execution_binding
            if 'workcell' in resolve_execution_binding(recovery_snapshot)['recovery_environment']:
                config=resolve_execution_binding(recovery_snapshot)['recovery_environment']['workcell']
                if config.get('facts_mode')=='bounded_measured':
                    from .bounded_workcell import BoundedWorkcellProvider
                    self.workcell_provider=BoundedWorkcellProvider(self,recovery_snapshot)
                else:
                    from .workcell_provider import WorkcellProvider
                    self.workcell_provider=WorkcellProvider(self,recovery_snapshot)
            self.get_logger().warning('serial recovery arbitration and bounded arm trajectories enabled; workcell readiness remains separately measured')
        self.create_service(SetBool, "/so101/enable", self._set_enabled)
        self.create_service(Trigger, "/so101/diagnostics", self._diagnostics)
        rate = float(self.get_parameter("publish_rate").value)
        self.create_timer(1.0 / rate, self._tick)
        self.create_timer(2.0,self._refresh_recovery_installation)
        self._publish_armed()
        self._publish_health()
        self.get_logger().warning(
            "physical follower connected; command gate is DISARMED. "
            f"position P coefficient={position_p_coefficient}. "
            f"serial read retries={num_read_retries}. "
            "Inspect /joint_states, then call /so101/enable explicitly."
        )

    def _load_recovery_snapshot(self, path):
        # Bring-up must provide observations even before recovery is deployed.
        # Retain a hard arming interlock; never reinterpret an error as shadow.
        self.recovery_setup_error = None
        try:
            return installed_snapshot(path)
        except (RuntimeError, ValueError, KeyError, OSError) as exc:
            self.recovery_setup_error = str(exc)
            self.get_logger().warning(
                'Recovery setup pending; continuing disarmed robot startup: '
                + self.recovery_setup_error
                + '. Automatic provisioning will be attempted after motor-bus connection.')
            return None

    def _publish_armed(self) -> None:
        self.armed_pub.publish(Bool(data=self.armed))

    def _publish_health(self) -> None:
        self.health_pub.publish(Bool(data=self.healthy))

    def _set_enabled(self, request: SetBool.Request, response: SetBool.Response):
        if request.data and not self._enforcement_can_arm():
            response.success = False
            response.message = 'arm refused: ' + (getattr(self, 'recovery_setup_error', None) or 'waiting for the installed online recovery and fresh observer/workcell lease')
            return response
        if request.data and not self.healthy:
            self.armed = False
            self.latest_command = None
            self.latest_command_at = 0.0
            self._publish_armed()
            response.success = False
            response.message = (
                "arm refused: follower bus has not completed "
                f"{self.healthy_reads_before_arm} consecutive reads"
            )
            self.get_logger().error(response.message)
            return response
        was_armed = self.armed
        self.armed = bool(request.data)
        if self.recovery_authority:
            now_ns = self.get_clock().now().nanoseconds
            if was_armed and not self.armed:
                self.recovery_authority.disarm(now_ns,restart_nominal=not self.first_handback_command)
                self.hold_target = None
            self.recovery_authority.active_after_ns = now_ns
        # A command from before the transition must never spring into motion.
        self.latest_command = None
        self.latest_command_at = 0.0
        self.timeout_warned = False
        self.commands_received = 0
        self.commands_applied = 0
        self._publish_armed()
        response.success = True
        response.message = "command gate armed; waiting for a fresh command" if self.armed else "command gate disarmed"
        self.get_logger().warning(response.message)
        return response

    def _on_command(self, msg: Float64MultiArray) -> None:
        if len(msg.data) != len(JOINT_ORDER) or not all(math.isfinite(v) for v in msg.data):
            self.get_logger().error("rejected command: expected six finite joint positions", throttle_duration_sec=1.0)
            return
        if self.recovery_authority:
            metadata = protocol_json(msg.layout.dim[0].label) if len(msg.layout.dim) == 1 else None
            if (not self._authority_ready() or
                    not self.recovery_authority.accept_command(list(msg.data), metadata,
                                                               self.get_clock().now().nanoseconds)):
                return
            # Preserve the first new-generation command while a transfer
            # callback or the next motor tick is pending. Later packets must
            # not replace the exact first candidate behind the output gate.
            if self.first_handback_command and self.latest_command is not None:
                return
            if self.first_handback_command and (self.hold_target is None or any(
                    abs(a - b) > self.recovery_authority.max_start_delta
                    for a, b in zip(msg.data, self.hold_target, strict=True))):
                self._protocol_fault('first handback command exceeds the approved start delta')
                return
        self.latest_command = list(msg.data)
        self.latest_command_at = time.monotonic()
        self.timeout_warned = False
        self.commands_received += 1
        if self.armed and (
            self.commands_received <= 5 or self.commands_received % 25 == 0
        ):
            measured = self.last_state or self.latest_command
            delta = [
                math.degrees(command - current)
                for command, current in zip(self.latest_command, measured, strict=True)
            ]
            self.get_logger().info(
                f"received command {self.commands_received}; "
                "requested delta degrees=["
                + ", ".join(f"{value:.1f}" for value in delta)
                + "]"
            )

    def _authority_ready(self):
        return (self.armed and self.healthy and self.last_state is not None and
                0 <= time.monotonic() - self.last_state_at <= self.command_timeout and
                self.recovery_authority.valid(self.last_state))

    def _controller_ready(self):
        # Reserving the sole command interface while disarmed is distinct from
        # permitting motor output. This breaks prepare/lease/arm circularity.
        return (self.healthy and self.last_state is not None and
                0 <= time.monotonic()-self.last_state_at <= self.command_timeout and
                self.recovery_authority.valid(self.last_state))

    def _refresh_recovery_installation(self):
        authority = self.recovery_authority
        if authority is None:
            return
        try:
            receipt=json.loads(installation_path().read_text())
            from .provisioning import provision,publish_provisioning
            prepared=provision(receipt,self.recovery_calibration)
            publish_provisioning(prepared)
            if self.armed or authority.active != authority.nominal or authority.latched:
                return  # publish changed configuration; never replace live controllers
            snapshot=installed_snapshot(require_online=True)
            verify_calibration(snapshot,self.recovery_calibration)
            if snapshot['execution_binding_hash'] != self.recovery_snapshot['execution_binding_hash']:
                raise ValueError('workcell topology changed; restart the disarmed robot stack to load it')
            if snapshot['managed_installation'] != self.recovery_snapshot['managed_installation']:
                self.enforcement_lease=EnforcementLease(snapshot)
                self.recovery_snapshot=snapshot
            self.recovery_setup_error=None
        except (OSError,RuntimeError,ValueError,KeyError,TypeError) as error:
            self.recovery_setup_error=str(error)

    def _on_enforcement_lease(self, msg):
        value = protocol_json(msg.data)
        if value is not None:
            self.enforcement_lease.receive(value,self.get_clock().now().nanoseconds,time.monotonic_ns())

    def _enforcement_ready(self):
        lease = getattr(self,'enforcement_lease',None)
        return not getattr(self,'recovery_setup_error',None) and (lease is None or lease.ready(self.get_clock().now().nanoseconds,time.monotonic_ns()))

    def _enforcement_can_arm(self):
        lease = getattr(self,'enforcement_lease',None)
        return not getattr(self,'recovery_setup_error',None) and (lease is None or lease.can_arm(self.get_clock().now().nanoseconds,time.monotonic_ns()))

    def _enforcement_hold(self):
        # The serial I/O owner enforces this even if policy/harness processes die.
        authority = self.recovery_authority
        self._send_target(self.last_state,verify=True)
        self.hold_target = list(self.last_state)
        self._clear_command_cache()
        if self.recovery_action_server:
            self.recovery_action_server.fault('installed recovery lease lost')
        authority.switched(authority.fallback,self.get_clock().now().nanoseconds)
        authority.invalidate(self.get_clock().now().nanoseconds)
        self.get_logger().error('enforcement lease lost; measured fallback hold latched; restart after resolving readiness')

    def _clear_command_cache(self):
        self.latest_command = None
        self.latest_command_at = 0.0
        self.timeout_warned = False

    def _on_recovery_request(self, msg):
        if self.recovery_authority.protocol(protocol_json(msg.data), self.get_clock().now().nanoseconds):
            self._clear_command_cache()
            if self._authority_ready():
                try:
                    self._read_measured_state()
                    if not self.recovery_authority.valid(self.last_state):
                        raise RuntimeError('measured hold outside approved limits')
                    self._send_target(self.last_state, verify=True)
                    self.hold_target = self.last_state.copy()
                except Exception as exc:
                    self._bus_fault(exc)
            else:
                self.hold_target = None

    def _list_controllers(self, request, response):
        authority = self.recovery_authority
        ready = self._controller_ready()
        response.controller = []
        for name in authority.controllers:
            owned = ready and name == authority.active
            state = self.controller_state_type()
            state.name = name
            state.type = 'rearguard/SO101SerialAuthority'
            state.state = 'active' if owned else 'inactive'
            state.claimed_interfaces = authority.claims if owned else []
            response.controller.append(state)
        return response

    def _switch_controller(self, request, response):
        authority = self.recovery_authority
        response.ok = False
        if not self._authority_ready():
            return response
        now_ns = self.get_clock().now().nanoseconds
        target = authority.switch_target(request.activate_controllers, request.deactivate_controllers,
                                         request.strictness, self.last_state, now_ns)
        if target is None:
            return response
        if target == authority.active:
            response.ok = True
            return response
        try:
            # All callbacks and serial I/O share the node's default mutually
            # exclusive callback group. No competing command can interleave.
            self._read_measured_state()
            if not authority.valid(self.last_state):
                return response
            self._send_target(self.last_state, verify=True)
            self.hold_target = self.last_state.copy()
            self._clear_command_cache()
            authority.switched(target, self.get_clock().now().nanoseconds)
            self.first_handback_command = target == authority.nominal and authority.transaction is not None
            response.ok = True
        except Exception as exc:
            self._bus_fault(exc)
        return response

    def _read_measured_state(self):
        positions = lerobot_to_radians(self.robot.get_observation())
        if not all(math.isfinite(value) for value in positions):
            raise RuntimeError('nonfinite encoder position')
        now = time.monotonic()
        dt = now - self.last_state_at
        self.last_velocity = ([(p - old) / dt for p, old in zip(positions, self.last_state, strict=True)]
                              if self.last_state is not None and 0 < dt <= self.command_timeout else [])
        self.last_state, self.last_state_at = positions, now

    def _send_target(self, target, verify=False):
        requested = radians_to_lerobot(target)
        sent = self.robot.send_action(requested)
        if verify:
            if not isinstance(sent, dict):
                raise RuntimeError('serial SDK did not acknowledge the hold target')
            actual = lerobot_to_radians(sent)
            if any(not math.isfinite(a) or abs(a - b) > 1e-6 for a, b in zip(actual, target, strict=True)):
                raise RuntimeError('serial SDK altered the measured hold target')
        self.last_requested_action = dict(requested)
        self.last_sent_action = dict(sent) if isinstance(sent, dict) else None
        self.last_action_wall_ns = str(time.time_ns())
        if getattr(self,'action_observation_pub',None) is not None and isinstance(sent,dict):
            self.action_observation_pub.publish(Float64MultiArray(data=lerobot_to_radians(sent)))

    def _bus_fault(self, exc):
        if getattr(self,'recovery_action_server',None):
            self.recovery_action_server.fault(str(exc))
        self.consecutive_read_successes = 0
        if self.healthy:
            self.healthy = False
            self._publish_health()
        self.armed = False
        self._clear_command_cache()
        self.hold_target = None
        if self.recovery_authority:
            self.recovery_authority.invalidate(self.get_clock().now().nanoseconds)
        self._publish_armed()
        self.get_logger().error(f'motor bus error; command gate disarmed: {exc}', throttle_duration_sec=1.0)

    def _protocol_fault(self, reason):
        self.armed = False
        self._clear_command_cache()
        self.hold_target = None
        self.recovery_authority.invalidate(self.get_clock().now().nanoseconds)
        self._publish_armed()
        self.get_logger().error('recovery handback disarmed: ' + reason)

    def _publish_recovery_status(self):
        authority = self.recovery_authority
        if authority is None:
            if getattr(self, 'recovery_setup_error', None):
                self.recovery_status_pub.publish(String(data=json.dumps({
                    'schema_version': 1, 'kind': 'so101_serial_authority_status',
                    'armed': self.armed, 'healthy': self.healthy,
                    'nominal_output_allowed': False, 'recovery_setup_error': self.recovery_setup_error,
                })))
            return
        ready = self._authority_ready()
        report = {
            'schema_version': 1, 'kind': 'so101_serial_authority_status',
            'driver_version': '0.4.0', 'driver_source_hash': self.driver_source_hash,
            'binding_hash': authority.binding_hash,
            **({'execution_binding_hash':authority.execution_hash} if authority.execution_hash is not None else {}),
            't_ns': self.get_clock().now().nanoseconds,
            'owner': authority.active if ready else None,
            'claimed_interfaces': authority.claims if ready else [],
            'armed': self.armed, 'healthy': self.healthy,
            'enforcement_lease_required': self.enforcement_lease is not None,
            'enforcement_lease_ready': self._enforcement_ready(),
            'nominal_output_allowed': ready and authority.output_allowed(),
            'command_epoch': authority.command_epoch,
            'transaction': authority.transaction,
            'first_handback_command_pending': self.first_handback_command,
            'commands_received': self.commands_received, 'commands_applied': self.commands_applied,
            'last_handback_command_ns': self.last_handback_command_ns,
            'last_handback_transaction': self.last_handback_transaction,
        }
        self.recovery_status_pub.publish(String(data=json.dumps(report, allow_nan=False)))

    def _diagnostics(self, request, response):
        # Use the existing serial owner, with control stopped. Never open a
        # competing bus connection or change torque, calibration, or targets.
        if self.armed:
            response.success = False
            response.message = "Stop the policy and run ./arm.sh off before reading diagnostics."
            return response
        report = {
            "schema_version": 1,
            "read_only": True,
            "captured_wall_ns": str(time.time_ns()),
            "calibration_file": str(getattr(self.robot, "calibration_fpath", "unknown")),
            "use_degrees": self.robot.config.use_degrees,
            "max_relative_target": self.robot.config.max_relative_target,
            "last_requested_action": self.last_requested_action,
            "last_sent_action": self.last_sent_action,
            "last_action_wall_ns": self.last_action_wall_ns,
            "motors": {},
            "errors": [],
        }
        for name in JOINT_ORDER:
            calibration = self.robot.bus.calibration.get(name)
            values = {
                "calibration": {
                    field: getattr(calibration, field, None)
                    for field in ("id", "drive_mode", "homing_offset", "range_min", "range_max")
                }
            }
            for register in (
                "Present_Position", "Goal_Position", "Min_Position_Limit",
                "Max_Position_Limit", "Torque_Enable", "P_Coefficient",
            ):
                try:
                    values[register] = int(self.robot.bus.read(
                        register, name, normalize=False, num_retry=2
                    ))
                except Exception as exc:
                    values[register] = None
                    report["errors"].append(f"{name}.{register}: {exc}")
            report["motors"][name] = values
        response.success = not report["errors"]
        response.message = json.dumps(report, sort_keys=True)
        return response

    def _tick(self) -> None:
        try:
            self._read_measured_state()
            self.consecutive_read_successes += 1
            if (
                not self.healthy
                and self.consecutive_read_successes >= self.healthy_reads_before_arm
            ):
                self.healthy = True
                self._publish_health()
                self.get_logger().info(
                    "follower bus healthy after "
                    f"{self.consecutive_read_successes} consecutive reads"
                )
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(JOINT_ORDER)
            msg.position = self.last_state
            # Derived from successive measured encoder positions, never from
            # commanded velocity. The first/gapped sample remains unknown.
            msg.velocity = self.last_velocity
            self.state_pub.publish(msg)

            if not self.armed:
                if getattr(self,'recovery_action_server',None):self.recovery_action_server.fault('physical command gate disarmed')
                return
            if (self.recovery_authority and not self._enforcement_ready() and
                    self.recovery_authority.active != self.recovery_authority.fallback):
                self._enforcement_hold()
                return
            if getattr(self,'recovery_action_server',None) and self.recovery_action_server.tick():
                return
            if self.recovery_authority and (not self.recovery_authority.output_allowed() or
                                            self.latest_command is None):
                if self.hold_target is not None:
                    self._send_target(self.hold_target)
                return
            if self.latest_command is None:
                return
            age = time.monotonic() - self.latest_command_at
            if age > self.command_timeout:
                if self.recovery_authority and self.first_handback_command:
                    self._protocol_fault('the first handback command expired before motor output')
                    return
                if not self.timeout_warned:
                    self.get_logger().warning(
                        f"command stream stale ({age:.3f}s); holding the last servo target"
                    )
                    self.timeout_warned = True
                return
            first = self.first_handback_command
            self._send_target(self.latest_command, verify=first)
            if first:
                self.last_handback_command_ns = self.get_clock().now().nanoseconds
                self.last_handback_transaction = self.recovery_authority.transaction.copy()
            self.first_handback_command = False
            self.commands_applied += 1
            if self.commands_applied == 1:
                self.get_logger().info(
                    "applied first fresh command to the physical follower motor bus"
                )
        except Exception as exc:  # keep ROS alive long enough to surface bus faults
            self._bus_fault(exc)
        finally:
            self._publish_recovery_status()

    def destroy_node(self):
        try:
            try:
                if getattr(self,'recovery_action_server',None):self.recovery_action_server.close()
            finally:
                if getattr(self,'workcell_provider',None):self.workcell_provider.close()
        finally:
            try:
                if getattr(self, "robot", None) is not None and self.robot.is_connected:
                    self.robot.disconnect()
            finally:
                result = super().destroy_node()
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = FollowerNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
