"""Typed ROS workcell protocol with a mock planner and fake measured plant."""
import json
import time
import unittest

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from moveit_msgs.srv import GetPlanningScene
from rosidl_runtime_py.convert import message_to_ordereddict

from retry_so101_hardware.workcell_provider import WorkcellProvider
from retry_so101_hardware.workcell_state import scene_revision


class WorkcellRosTest(unittest.TestCase):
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
