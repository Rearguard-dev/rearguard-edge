"""Measured controller readiness for bounded history recovery, without a scene.

This provider never claims environmental clearance or payload modelling. Motion
is admitted by a separate bounded capability and the serial trajectory guard.
"""
import json
import math
import threading
import time

from .execution_binding import resolve_execution_binding, digest
from .recovery_authority import protocol_json


class BoundedState:
    def __init__(self, snapshot):
        self.snapshot = snapshot
        binding = resolve_execution_binding(snapshot)
        self.env = binding['recovery_environment']
        self.arm = binding['recovery_adapters']['arm']
        self.joints = binding['joint_order']
        self.epoch = self.context_at = self.measured = None
        self.age = 100_000_000

    def context(self, value, now, receipt):
        if (value.get('kind') != 'observation_context' or value.get('schema_version') != 1 or
                value.get('provider_id') != self.env['provider_id'] or
                value.get('binding_hash') != self.snapshot['binding_hash'] or
                value.get('execution_binding_hash') != self.snapshot['execution_binding_hash'] or
                type(value.get('epoch')) is not int or type(value.get('t_ns')) is not int or
                not 0 <= now-value['t_ns'] <= 2_000_000_000):
            return False
        self.epoch, self.context_at = value['epoch'], receipt
        return True

    def joints_update(self, names, positions, velocities, stamp, now, receipt):
        self.measured = None
        if (len(set(names)) != len(names) or len(names) != len(positions) or len(names) != len(velocities) or
                not set(self.joints).issubset(names) or not 0 <= now-stamp <= self.age or
                not all(math.isfinite(x) for x in (*positions, *velocities))):
            return False
        indices = [names.index(joint) for joint in self.joints]
        self.measured = (stamp, receipt, [positions[i] for i in indices], [velocities[i] for i in indices])
        return True

    def state(self, driver, now, receipt):
        if (self.epoch is None or self.context_at is None or self.measured is None or
                not 0 <= receipt-self.context_at <= 2_000_000_000 or
                not 0 <= now-self.measured[0] <= self.age or
                not 0 <= receipt-self.measured[1] <= self.age):
            return None
        positions, velocities = self.measured[2:]
        bounded = all(lo <= q <= hi for q, lo, hi in zip(positions,self.env['command_lower'],self.env['command_upper']))
        authority, server = driver.recovery_authority, driver.recovery_action_server
        valid = bool(driver.healthy and bounded and not authority.latched)
        stopped = all(abs(velocities[self.joints.index(j)]) <= self.arm['stopped_velocity'] for j in self.arm['joint_order'])
        no_goal = (server is not None and not server.reserved and server.handle is None and
                   (server.validation is None or server.validation.done()))
        nominal = authority.active == authority.nominal and not driver.first_handback_command
        values = {'recovery_entry': valid,
            'recovery_stage_complete': valid and stopped and no_goal,
            'physical_ready': valid and stopped and no_goal,
            'incident_cleared': valid and nominal}
        # The legacy channel field is a control-envelope identity in this mode,
        # explicitly labelled below; it does not identify a planning scene.
        revision = self.snapshot['execution_binding_hash']
        return {'schema_version':1, 'provider_id':self.env['provider_id'],
            'binding_hash':self.snapshot['binding_hash'], 'execution_binding_hash':revision,
            'epoch':self.epoch, 't_ns':min(now,self.measured[0]), 'scene_revision':revision,
            'state_revision':digest([revision,authority.command_epoch,valid]),
            'motion_scope':'bounded_measured', 'workspace_collision_checked':False,
            'control_valid':valid, 'disengaged':False, 'payload_modelled':False,
            'quiescent':stopped,
            'predicates':{key:{'observable':True,'satisfied':values[key]} for key in self.env['predicate_ids']}}


class BoundedWorkcellProvider:
    def __init__(self, driver, snapshot):
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from std_msgs.msg import String
        self.driver = driver
        self.core = BoundedState(snapshot)
        self.node = Node('rearguard_so101_bounded_recovery', context=driver.context)
        self.executor = SingleThreadedExecutor(context=driver.context)
        self.publisher = self.node.create_publisher(String, self.core.env['state_topic'],4)
        self.node.create_subscription(String,self.core.env['request_topic'],self.context,8)
        topics = [t['name'] for t in snapshot['binding']['topics'] if t['role']=='joint_state']
        if len(topics) != 1:raise ValueError('One measured joint source required')
        self.node.create_subscription(JointState, topics[0],self.joints,qos_profile_sensor_data)
        self.node.create_timer(.025,self.tick)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin,name='rearguard-bounded-recovery',daemon=True)
        self.thread.start()

    def now(self):return self.node.get_clock().now().nanoseconds

    def context(self,msg):
        value = protocol_json(msg.data)
        if value is not None:self.core.context(value,self.now(),time.monotonic_ns())

    def joints(self,msg):
        self.core.joints_update(list(msg.name),list(msg.position),list(msg.velocity),
            msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec,self.now(),time.monotonic_ns())

    def tick(self):
        from std_msgs.msg import String
        value = self.core.state(self.driver,self.now(),time.monotonic_ns())
        if value is not None:self.publisher.publish(String(data=json.dumps(value,allow_nan=False)))

    def close(self):
        self.executor.shutdown(timeout_sec=2.)
        self.thread.join(timeout=2.)
        self.node.destroy_node()
