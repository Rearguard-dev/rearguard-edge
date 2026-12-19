"""Typed ROS workcell protocol with a mock planner and fake measured plant."""
import json
import time
import unittest
import hashlib
import tempfile
from pathlib import Path
from types import SimpleNamespace

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from moveit_msgs.srv import GetPlanningScene,GetStateValidity,ApplyPlanningScene
from moveit_msgs.msg import AttachedCollisionObject
from rosidl_runtime_py.convert import message_to_ordereddict

from retry_so101_hardware.workcell_provider import WorkcellProvider
from retry_so101_hardware.workcell_state import scene_revision


class WorkcellRosTest(unittest.TestCase):
    def test_builtin_facts_use_actual_scene_and_validity_services_without_failure_inference(self):
        rclpy.init();node=Node('builtin_workcell_test')
        executor=SingleThreadedExecutor();executor.add_node(node)
        order=['a','b','c','d','e','gripper']
        scene=GetPlanningScene.Response().scene;scene.name='qualified-scene';scene.robot_model_name='so101'
        payload=AttachedCollisionObject();payload.object.id='payload';payload.link_name='tool'
        scene.robot_state.attached_collision_objects=[payload]
        expected=scene_revision(message_to_ordereddict(scene))
        root=tempfile.TemporaryDirectory();path=Path(root.name)/'scene.json'
        path.write_text(json.dumps(message_to_ordereddict(scene)))
        checks=[];applied=[];collision_free=True
        def validity(request,response):
            checks.append(request.robot_state.joint_state.name);response.valid=collision_free;return response
        def apply(request,response):
            applied.append(request.scene);response.success=True;return response
        def get_scene(request,response):response.scene=scene;return response
        services=[node.create_service(GetPlanningScene,'/builtin/scene',get_scene),
            node.create_service(GetStateValidity,'/builtin/validity',validity),
            node.create_service(ApplyPlanningScene,'/builtin/apply',apply)]
        binding={'joint_order':order,'topics':[{'role':'joint_state','name':'/builtin/joints'}],
            'recovery_adapters':{'arm':{'joint_order':order[:-1],'stopped_velocity':.05},
                'moveit':{'group':'arm','state_validity_service':'/builtin/validity'}},
            'recovery_environment':{'provider_id':'builtin','schema_version':1,
                'command_lower':[-1.]*6,'command_upper':[1.]*6,
                'predicate_ids':['recovery_entry','recovery_stage_complete','physical_ready','incident_cleared'],
                'state_topic':'/rearguard/builtin/state','request_topic':'/rearguard/builtin/request',
                'ack_topic':'/rearguard/builtin/ack','workcell':{'schema_version':1,'facts_mode':'scene_validity',
                    'facts_topic':'/rearguard/builtin/facts','planning_scene_service':'/builtin/scene',
                    'scene_apply_service':'/builtin/apply','scene_file':str(path),
                    'scene_sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
                    'expected_scene_revision':expected,'payload_attachment_ids':['payload']}}}
        node.healthy=True;node.first_handback_command=False
        node.recovery_authority=SimpleNamespace(active='nominal',nominal='nominal',latched=False,command_epoch='initial')
        node.recovery_action_server=SimpleNamespace(reserved=False,handle=None,validation=None)
        provider=WorkcellProvider(node,{'binding':binding,'binding_hash':'a'*64,'execution_binding_hash':'b'*64})
        request_pub=node.create_publisher(String,'/rearguard/builtin/request',8)
        joints_pub=node.create_publisher(JointState,'/builtin/joints',4)
        received=[];node.create_subscription(String,'/rearguard/builtin/state',lambda m:received.append(json.loads(m.data)),4)
        def feed():
            now=node.get_clock().now();identity={'schema_version':1,'binding_hash':'a'*64,
                'execution_binding_hash':'b'*64,'provider_id':'builtin','epoch':3,'t_ns':now.nanoseconds}
            request_pub.publish(String(data=json.dumps({**identity,'kind':'observation_context'})))
            joint=JointState();joint.header.stamp=now.to_msg();joint.name=order
            joint.position=[0.]*6;joint.velocity=[0.]*6;joints_pub.publish(joint)
        timer=node.create_timer(.02,feed)
        def wait(predicate,seconds=4):
            end=time.monotonic()+seconds
            while not predicate() and time.monotonic()<end:executor.spin_once(timeout_sec=.005)
            self.assertTrue(predicate())
        try:
            wait(lambda:bool(received))
            self.assertEqual(len(applied),1);self.assertEqual(checks[-1],order)
            self.assertTrue(received[-1]['predicates']['physical_ready']['satisfied'])
            collision_free=False
            wait(lambda:bool(received) and not received[-1]['disengaged'])
            self.assertFalse(received[-1]['predicates']['physical_ready']['satisfied'])
            scene.name='changed'
            end=time.monotonic()+.3
            while time.monotonic()<end:executor.spin_once(timeout_sec=.005)
            before=len(received);end=time.monotonic()+.2
            while time.monotonic()<end:executor.spin_once(timeout_sec=.005)
            self.assertEqual(len(received),before)
        finally:
            node.destroy_timer(timer);provider.close()
            for service in services:node.destroy_service(service)
            executor.shutdown();node.destroy_node();rclpy.shutdown();root.cleanup()

    def test_live_scene_and_qualified_facts_are_both_required(self):
        rclpy.init()
        node = Node('workcell_protocol_test')
        executor = SingleThreadedExecutor();executor.add_node(node)
        order = ['a','b','c','d','e','gripper']
        binding = {'joint_order':order,'topics':[{'role':'joint_state','name':'/test_cell/joints'}],
            'recovery_adapters':{'arm':{'joint_order':order[:-1],'stopped_velocity':.05}},
            'recovery_environment':{'provider_id':'test_cell','schema_version':1,
                'command_lower':[-1.]*6,'command_upper':[1.]*6,
                'predicate_ids':['recovery_entry','recovery_stage_complete','physical_ready','incident_cleared'],
                'state_topic':'/rearguard/test_cell/state','request_topic':'/rearguard/test_cell/request',
                'ack_topic':'/rearguard/test_cell/ack','workcell':{'schema_version':1,
                    'facts_topic':'/rearguard/test_cell/facts','planning_scene_service':'/test_cell/scene'}}}
        snapshot = {'binding':binding,'binding_hash':'a'*64,'execution_binding_hash':'b'*64}
        scene = GetPlanningScene.Response().scene
        scene.name = 'qualified-test-scene'
        def serve(request,response):
            response.scene = scene
            return response
        service = node.create_service(GetPlanningScene,'/test_cell/scene',serve)
        provider = WorkcellProvider(node,snapshot)
        requests = node.create_publisher(String,'/rearguard/test_cell/request',8)
        facts_pub = node.create_publisher(String,'/rearguard/test_cell/facts',4)
        joints_pub = node.create_publisher(JointState,'/test_cell/joints',4)
        received = []
        subscription = node.create_subscription(String,'/rearguard/test_cell/state',
            lambda msg:received.append(json.loads(msg.data)),4)
        expected_scene = scene_revision(message_to_ordereddict(scene))
        send_facts = False
        def feed():
            now = node.get_clock().now()
            identity = {'schema_version':1,'binding_hash':'a'*64,'execution_binding_hash':'b'*64,
                'provider_id':'test_cell','epoch':3,'t_ns':now.nanoseconds}
            requests.publish(String(data=json.dumps({**identity,'kind':'observation_context'})))
            joints = JointState();joints.header.stamp=now.to_msg()
            joints.name=order;joints.position=[0.]*6;joints.velocity=[0.]*6
            joints_pub.publish(joints)
            if send_facts:
                facts_pub.publish(String(data=json.dumps({**identity,'state_revision':'physical1',
                    'scene_revision':expected_scene,'disengaged':True,'payload_modelled':True,
                    'predicates':{k:{'observable':True,'satisfied':True}
                        for k in binding['recovery_environment']['predicate_ids']}})))
        timer = node.create_timer(.02,feed)
        def spin(duration):
            end=time.monotonic()+duration
            while time.monotonic()<end:
                executor.spin_once(timeout_sec=.005)
        try:
            spin(.5)
            self.assertEqual(received,[],'planner/joints alone must not invent physical readiness')
            send_facts=True
            deadline=time.monotonic()+5
            while not received and time.monotonic()<deadline:
                spin(.05)
            self.assertTrue(received,'fresh qualified workcell state was not published')
            self.assertEqual(received[-1]['scene_revision'],expected_scene)
            self.assertTrue(received[-1]['quiescent'])
            scene.name='changed-scene'
            spin(.3)
            before=len(received);spin(.2)
            self.assertEqual(len(received),before,'old facts cannot authorize a changed planner scene')
        finally:
            node.destroy_timer(timer);provider.close()
            node.destroy_subscription(subscription);node.destroy_service(service)
            executor.shutdown();node.destroy_node();rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
