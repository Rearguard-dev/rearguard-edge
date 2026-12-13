"""Automatically hosted ROS workcell adapter; never publishes motor commands.

The qualified facts source supplies physical predicates. This adapter checks
them against measured joints and the live planner's actual planning scene.
"""
import json
import threading
import time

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
        from moveit_msgs.srv import GetPlanningScene
        from moveit_msgs.msg import PlanningSceneComponents
        from rosidl_runtime_py.convert import message_to_ordereddict
        self.node = Node('rearguard_so101_workcell',context=driver.context)
        self.executor = SingleThreadedExecutor(context=driver.context)
        self.core = WorkcellState(snapshot)
        self.planner = None
        self.pending = None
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
                    binding['recovery_adapters']['moveit'])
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
        if self.pending is not None and self.pending.done():
            try:
                if now-self.request_at <= self.core.age:
                    self.core.planning_scene(self.convert(self.pending.result().scene),now)
            except Exception as error:
                self.node.get_logger().error('planning scene unavailable: '+str(error),throttle_duration_sec=2.)
            self.pending = None
        if self.pending is not None and now-self.request_at > self.core.age:
            self.client.remove_pending_request(self.pending)
            self.pending = None
        if self.pending is None and self.client.service_is_ready():
            self.request_at = now
            self.pending = self.client.call_async(self.query)
        value = self.core.state(self.now(),now)
        if value is not None:
            self.publisher.publish(String(data=json.dumps(value,allow_nan=False)))

    def close(self):
        self.executor.shutdown(timeout_sec=2.)
        self.thread.join(timeout=2.)
        self.node.destroy_node()
        if self.planner is not None:
            self.planner.close()
