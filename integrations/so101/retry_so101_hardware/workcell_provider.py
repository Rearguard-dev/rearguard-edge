"""Automatically hosted ROS workcell adapter; never publishes motor commands.

The qualified facts source supplies physical predicates. This adapter checks
them against measured joints and the live planner's actual planning scene.
"""
import json
import threading
import time
import hashlib
from pathlib import Path

from .execution_binding import resolve_execution_binding
from .recovery_authority import protocol_json
from .workcell_state import WorkcellState


class WorkcellProvider:
    def __init__(self,driver,snapshot):
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import String
        from sensor_msgs.msg import JointState
        from moveit_msgs.srv import GetPlanningScene, GetStateValidity, ApplyPlanningScene
        from moveit_msgs.msg import PlanningSceneComponents
        from rosidl_runtime_py.convert import message_to_ordereddict
        self.node = Node('rearguard_so101_workcell',context=driver.context)
        self.executor = SingleThreadedExecutor(context=driver.context)
        self.core = WorkcellState(snapshot)
        self.planner = None
        self.pending = None
        self.driver = driver
        self.scene_message = None
        self.validity_pending = self.validity = None
        self.request_at = 0
        self.convert = message_to_ordereddict
        binding = resolve_execution_binding(snapshot)
        env,config = self.core.env,self.core.env['workcell']
        self.publisher = self.node.create_publisher(String,env['state_topic'],4)
        self.context_publisher = self.node.create_publisher(String,config['facts_topic']+'/context',1)
        self.node.create_subscription(String,env['request_topic'],self.context,8)
        self.node.create_subscription(String,config['facts_topic'],self.facts,4)
        joint_topics = [t['name'] for t in binding['topics'] if t['role']=='joint_state']
        if len(joint_topics) != 1:
            raise ValueError('one measured workcell joint source required')
        self.node.create_subscription(JointState,joint_topics[0],self.joints,qos_profile_sensor_data)
        self.client = self.node.create_client(GetPlanningScene,config['planning_scene_service'])
        self.validity_client = self.node.create_client(GetStateValidity,
            binding['recovery_adapters']['moveit']['state_validity_service']) if config.get('facts_mode')=='scene_validity' else None
        self.validity_request_type = GetStateValidity.Request
        self.arm_group = binding['recovery_adapters'].get('moveit',{}).get('group')
        self.scene_apply_client=self.scene_apply_pending=None
        self.scene_apply_at=0;self.scene_apply_retry=0
        self.scene_applied='scene_file' not in config
        if not self.scene_applied:
            from .provisioning import planning_scene_from_dict
            raw=Path(config['scene_file']).read_bytes()
            if hashlib.sha256(raw).hexdigest()!=config['scene_sha256']:
                raise ValueError('qualified planning scene changed')
            self.scene_apply_request=ApplyPlanningScene.Request()
            self.scene_apply_request.scene=planning_scene_from_dict(json.loads(raw))
            self.scene_apply_request.scene.is_diff=True
            self.scene_apply_client=self.node.create_client(ApplyPlanningScene,config['scene_apply_service'])
        self.query = GetPlanningScene.Request()
        self.query.components.components = (PlanningSceneComponents.SCENE_SETTINGS |
            PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS | PlanningSceneComponents.WORLD_OBJECT_GEOMETRY |
            PlanningSceneComponents.OCTOMAP | PlanningSceneComponents.TRANSFORMS |
            PlanningSceneComponents.ALLOWED_COLLISION_MATRIX | PlanningSceneComponents.LINK_PADDING_AND_SCALING)
        self.timer = self.node.create_timer(.025,self.tick)
        self.executor.add_node(self.node)
        try:
            if 'planner' in config:
                from .planning_runtime import PlanningRuntime
                self.planner = PlanningRuntime(config['planner'],config['planning_scene_service'],
                    binding['recovery_adapters']['moveit'],config.get('scene_apply_service'))
            self.thread = threading.Thread(target=self.executor.spin,name='rearguard-workcell',daemon=True)
            self.thread.start()
        except BaseException:
            if self.planner is not None:self.planner.close()
            self.executor.shutdown(timeout_sec=2.)
            self.node.destroy_node()
            raise

    def now(self):
        return self.node.get_clock().now().nanoseconds

    def context(self,msg):
        from std_msgs.msg import String
        value = protocol_json(msg.data)
        if value is not None and self.core.context(value,self.now(),time.monotonic_ns()):
            self.context_publisher.publish(String(data=json.dumps({**value,
                'kind':'workcell_facts_context','scene_revision':self.core.scene},allow_nan=False)))

    def facts(self,msg):
        value = protocol_json(msg.data)
        if value is not None:
            self.core.receive_facts(value,self.now(),time.monotonic_ns())

    def joints(self,msg):
        self.core.joint_state(list(msg.name),list(msg.position),list(msg.velocity),
            msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec,self.now(),time.monotonic_ns())

    def tick(self):
        from std_msgs.msg import String
        now = time.monotonic_ns()
        if not self.scene_applied:
            if self.scene_apply_pending is not None and self.scene_apply_pending.done():
                try:self.scene_applied=self.scene_apply_pending.result().success
                except Exception:self.scene_applied=False
                self.scene_apply_pending=None
                self.scene_apply_retry=now+1_000_000_000
            if self.scene_apply_pending is not None and now-self.scene_apply_at>2_000_000_000:
                self.scene_apply_client.remove_pending_request(self.scene_apply_pending)
                self.scene_apply_pending=None;self.scene_apply_retry=now+1_000_000_000
            if not self.scene_applied and self.scene_apply_pending is None and now>=self.scene_apply_retry and self.scene_apply_client.service_is_ready():
                self.scene_apply_at=now
                self.scene_apply_pending=self.scene_apply_client.call_async(self.scene_apply_request)
            if not self.scene_applied:return
        if self.pending is not None and self.pending.done():
            try:
                if now-self.request_at <= self.core.age:
                    self.scene_message=self.pending.result().scene
                    self.core.planning_scene(self.convert(self.scene_message),now)
            except Exception as error:
                self.node.get_logger().error('planning scene unavailable: '+str(error),throttle_duration_sec=2.)
            self.pending = None
        if self.pending is not None and now-self.request_at > self.core.age:
            self.client.remove_pending_request(self.pending)
            self.pending = None
        if self.pending is None and self.client.service_is_ready():
            self.request_at = now
            self.pending = self.client.call_async(self.query)
        if self.validity_client is not None:
            if self.validity_pending is not None and self.validity_pending.done():
                try:
                    valid=self.validity_pending.result().valid
                    self.validity={**self.validity_input,'valid':valid,'received':now}
                except Exception:
                    self.validity=None
                self.validity_pending=None
            if self.validity_pending is not None and now-self.validity_at>self.core.age:
                self.validity_client.remove_pending_request(self.validity_pending)
                self.validity_pending=None;self.validity=None
            if (self.validity_pending is None and self.validity_client.service_is_ready() and
                    self.core.measured is not None and self.scene_message is not None):
                request=self.validity_request_type();request.group_name=self.arm_group
                request.robot_state.joint_state.name=list(self.core.joints)
                request.robot_state.joint_state.position=list(self.core.measured[1])
                request.robot_state.attached_collision_objects=list(self.scene_message.robot_state.attached_collision_objects)
                self.validity_input={'joint_stamp':self.core.measured[0],'scene':self.core.scene}
                self.validity_at=now;self.validity_pending=self.validity_client.call_async(request)
            from .provisioning import geometric_facts
            try:
                facts=geometric_facts(self.core,self.driver,self.validity,self.scene_message,self.now(),now)
                if facts is not None:self.core.receive_facts(facts,self.now(),now)
            except (KeyError,ValueError,TypeError,AttributeError) as error:
                self.node.get_logger().error('physical workcell facts unavailable: '+str(error),throttle_duration_sec=2.)
        value = self.core.state(self.now(),now)
        if value is not None:
            self.publisher.publish(String(data=json.dumps(value,allow_nan=False)))

    def close(self):
        self.executor.shutdown(timeout_sec=2.)
        self.thread.join(timeout=2.)
        self.node.destroy_node()
        if self.planner is not None:
            self.planner.close()
