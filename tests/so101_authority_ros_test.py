"""Actual ROS controller services and policy gate, fake serial plant, no hardware."""
import json
import time
import unittest
import os
import sys
import tempfile
from pathlib import Path
from types import ModuleType
from unittest.mock import patch
from types import SimpleNamespace

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from controller_manager_msgs.msg import ControllerState
from controller_manager_msgs.srv import ListControllers, SwitchController
from std_msgs.msg import Bool, Float64MultiArray, MultiArrayDimension, String
from sensor_msgs.msg import JointState

from recovery_client import RecoveryClientGate
from retry_so101_hardware.follower_node import FollowerNode
from retry_so101_hardware.installed_recovery import EnforcementLease, LEASE_TOPIC
from retry_so101_hardware.recovery_authority import SerialRecoveryAuthority
from retry_so101_hardware.units import JOINT_ORDER, radians_to_lerobot
from retry_so101_hardware.execution_binding import digest


class FakeSerialDriver(FollowerNode):
    def __init__(self,snapshot):
        # Skip only motor construction. Exercise the shipped callbacks/timer.
        Node.__init__(self,'test_installed_serial_boundary')
        self.driver_source_hash='test-fake-plant'
        self.recovery_authority=SerialRecoveryAuthority(snapshot,.25)
        self.enforcement_lease=EnforcementLease(snapshot)
        self.recovery_action_server=self.workcell_provider=None
        self.armed=False;self.healthy=True
        self.last_state=[0.]*6;self.last_velocity=[0.]*6;self.last_state_at=time.monotonic()
        self.latest_command=None;self.latest_command_at=0.;self.hold_target=None
        self.command_timeout=.25;self.timeout_warned=False
        self.first_handback_command=False
        self.last_handback_command_ns=self.last_handback_transaction=None
        self.commands_received=self.commands_applied=0
        self.consecutive_read_successes=self.healthy_reads_before_arm=1
        self.sent=[]
        self.last_requested_action=self.last_sent_action=self.last_action_wall_ns=None
        self.robot=SimpleNamespace(get_observation=lambda:radians_to_lerobot(self.last_state),
            send_action=self.send,is_connected=False)
        self.state_pub=self.create_publisher(JointState,'/test_serial/joints',10)
        self.armed_pub=self.create_publisher(Bool,'/test_serial/armed',1)
        self.health_pub=self.create_publisher(Bool,'/test_serial/healthy',1)
        self.recovery_status_pub=self.create_publisher(String,'/test_serial/status',1)
        self.controller_state_type=ControllerState
        a=self.recovery_authority
        self.create_service(ListControllers,'/'+a.manager+'/list_controllers',self._list_controllers)
        self.create_service(SwitchController,'/'+a.manager+'/switch_controller',self._switch_controller)
        self.create_subscription(String,a.request_topic,self._on_recovery_request,8)
        self.create_subscription(String,LEASE_TOPIC,self._on_enforcement_lease,1)
        self.create_subscription(Float64MultiArray,a.command_topic,self._on_command,10)
        self.timer=self.create_timer(.02,self._tick)

    def send(self,value):
        self.sent.append(dict(value))
        return dict(value)


class AuthorityRosTest(unittest.TestCase):
    def test_real_driver_configuration_bootstraps_disarmed_without_an_approved_route(self):
        modules={}
        for name in ['lerobot','lerobot.robots','lerobot.robots.so_follower',
                     'lerobot.robots.so_follower.config_so_follower','lerobot.robots.so_follower.so_follower']:
            module=ModuleType(name);module.__path__=[];modules[name]=module
        sent=[]
        class Robot:
            is_calibrated=True
            def __init__(self,config):
                self.config=config;self.is_connected=False
                self.bus=SimpleNamespace(calibration={name:SimpleNamespace(id=i+1,drive_mode=0,
                    homing_offset=0,range_min=0,range_max=4095) for i,name in enumerate(JOINT_ORDER)})
            def connect(self,calibrate=False):self.is_connected=True
            def disconnect(self):self.is_connected=False
            def get_observation(self):return radians_to_lerobot([0.]*6)
            def send_action(self,value):sent.append(value);return value
        modules['lerobot.robots.so_follower.config_so_follower'].SO101FollowerConfig=lambda **v:SimpleNamespace(**v)
        modules['lerobot.robots.so_follower.so_follower'].SO101Follower=Robot
        with tempfile.TemporaryDirectory() as directory,patch.dict(sys.modules,modules),patch.dict(os.environ,
            {'XDG_STATE_HOME':str(Path(directory)/'state'),'XDG_CONFIG_HOME':str(Path(directory)/'config'),'XDG_DATA_HOME':str(Path(directory)/'data')}):
            binding={'robot':'so101','clock':'ros_system','joint_order':list(JOINT_ORDER),'command_interface':'position',
                'topics':[{'name':'/joint_states','role':'joint_state','type':'sensor_msgs/msg/JointState'}]}
            receipt={'schema_version':1,'kind':'recovery_installation','profile_id':'test-bootstrap',
                'binding':binding,'binding_hash':digest(binding),'status':'blocked','deployments':{},
                'domain_id':int(os.environ.get('ROS_DOMAIN_ID','0')),'updated_wall_ns':time.time_ns(),
                'blockers':['workspace is not registered']}
            state=Path(directory)/'state/rearguard/service';state.mkdir(parents=True)
            (state/'recovery-installation.json').write_text(json.dumps(receipt))
            rclpy.init(args=['--ros-args','-p','port:=fake','-p','healthy_reads_before_arm:=1'])
            driver=FollowerNode();executor=SingleThreadedExecutor();executor.add_node(driver)
            observer=Node('test_bounded_bootstrap_observer');executor.add_node(observer)
            try:
                deadline=time.monotonic()+.2
                while time.monotonic()<deadline:executor.spin_once(timeout_sec=.01)
                self.assertIsNotNone(driver.recovery_authority)
                self.assertIsNotNone(driver.recovery_action_server)
                self.assertTrue(driver._controller_ready())
                report=driver._list_controllers(None,SimpleNamespace())
                self.assertEqual([x.name for x in report.controller if x.state=='active'],['rearguard_so101_nominal'])
                self.assertFalse(driver._set_enabled(SimpleNamespace(data=True),SimpleNamespace()).success)
                self.assertEqual(sent,[])
                provision=json.loads((state/'control-provisioning.json').read_text())
                self.assertTrue(provision['ready_for_routes'])
                self.assertFalse(provision['blockers'])
                self.assertEqual(provision['installation_kind'],'bounded_measured')
                self.assertIsNotNone(driver.workcell_provider)
                received=[]
                observer.create_subscription(String,'/rearguard/so101/state',lambda m:received.append(json.loads(m.data)),4)
                requests=observer.create_publisher(String,'/rearguard/so101/request',8)
                deadline=time.monotonic()+3;next_context=0
                while time.monotonic()<deadline and not received:
                    if time.monotonic()>=next_context:
                        next_context=time.monotonic()+.2
                        requests.publish(String(data=json.dumps({'schema_version':1,'kind':'observation_context',
                        'provider_id':'rearguard_so101_workcell','binding_hash':digest(binding),
                        'execution_binding_hash':driver.recovery_snapshot['execution_binding_hash'],
                        'epoch':1,'t_ns':observer.get_clock().now().nanoseconds})))
                    executor.spin_once(timeout_sec=.01)
                self.assertTrue(received,'installed bounded provider must produce readiness without any planner; '+
                    repr({'epoch':driver.workcell_provider.core.epoch,'measured':driver.workcell_provider.core.measured,
                          'healthy':driver.healthy,'context_at':driver.workcell_provider.core.context_at}))
                self.assertTrue(received[-1]['predicates']['physical_ready']['satisfied'])
                self.assertFalse(received[-1]['workspace_collision_checked'])
                self.assertFalse(received[-1]['disengaged'])
                self.assertFalse(received[-1]['payload_modelled'])
                self.assertEqual(sent,[],'readiness publication cannot arm or send motor targets')
            finally:
                executor.shutdown();observer.destroy_node();driver.destroy_node();rclpy.shutdown()

    def test_controller_takeover_verified_release_and_observer_loss(self):
        rclpy.init()
        binding={'clock':'ros_system','joint_order':list(JOINT_ORDER),'command_interface':'position',
            'controller_manager':{'id':'rearguard_test_manager'},
            'nominal_controller':{'id':'rearguard_test_nominal','command_topic':'/rearguard/test/commands'},
            'recovery_controller':{'id':'rearguard_test_recovery'},'fallback_controller':{'id':'rearguard_test_hold'},
            'recovery_environment':{'schema_version':1,'provider_id':'test_cell',
                'state_topic':'/rearguard/test/state','request_topic':'/rearguard/test/request',
                'ack_topic':'/rearguard/test/ack','command_lower':[-1.]*5+[0.],
                'command_upper':[1.]*6,'max_start_delta':.1}}
        snapshot={'binding':binding,'binding_hash':'a'*64,'execution_binding_hash':'b'*64,
            'managed_installation':{'profile_id':'test','deployments':{'grasp':'d1'}}}
        driver=FakeSerialDriver(snapshot);node=Node('test_coordinator_and_policy')
        executor=SingleThreadedExecutor();executor.add_node(driver);executor.add_node(node)
        gate=RecoveryClientGate(snapshot)
        requests=node.create_publisher(String,gate.request_topic,8)
        commands=node.create_publisher(Float64MultiArray,gate.command_topic,10)
        leases=node.create_publisher(String,LEASE_TOPIC,1)
        switch=node.create_client(SwitchController,'/rearguard_test_manager/switch_controller')
        send_leases=False
        def beat():
            if send_leases:
                leases.publish(String(data=json.dumps({'schema_version':1,'kind':'enforcement_lease',
                    'binding_hash':'a'*64,'execution_binding_hash':'b'*64,
                    **snapshot['managed_installation'],'observer_id':'actual-test-observer',
                    't_ns':node.get_clock().now().nanoseconds,'ready':True,'entry_ready':True})))
        timer=node.create_timer(.02,beat)
        def spin(duration):
            until=time.monotonic()+duration
            while time.monotonic()<until:executor.spin_once(timeout_sec=.005)
        def change(target):
            value=SwitchController.Request();value.activate_controllers=[target]
            value.deactivate_controllers=[driver.recovery_authority.active];value.strictness=2
            future=switch.call_async(value)
            end=time.monotonic()+3
            while not future.done() and time.monotonic()<end:executor.spin_once(timeout_sec=.01)
            self.assertTrue(future.done());self.assertTrue(future.result().ok)
        def publish(command):
            message=Float64MultiArray();message.data=command
            dim=MultiArrayDimension();dim.label=json.dumps({'schema_version':1,
                'binding_hash':gate.binding_hash,'execution_binding_hash':gate.execution_hash,
                'command_epoch':gate.command_epoch,'t_ns':node.get_clock().now().nanoseconds})
            message.layout.dim=[dim];commands.publish(message)
        def protocol(kind,tx):
            message={'schema_version':1,'binding_hash':'a'*64,'execution_binding_hash':'b'*64,
                'kind':kind,'transaction':tx}
            requests.publish(String(data=json.dumps(message)));gate.handle(message);spin(.05)
        try:
            spin(.3)
            listing=node.create_client(ListControllers,'/rearguard_test_manager/list_controllers')
            future=listing.call_async(ListControllers.Request())
            deadline=time.monotonic()+3
            while not future.done() and time.monotonic()<deadline:executor.spin_once(timeout_sec=.01)
            self.assertTrue(future.done())
            self.assertEqual([x.name for x in future.result().controller if x.state=='active'],
                [driver.recovery_authority.nominal],'disarmed interface reservation must permit controller preparation')
            self.assertEqual(driver.sent,[],'disarmed preparation must not write a motor target')
            self.assertFalse(driver._set_enabled(SimpleNamespace(data=True),SimpleNamespace()).success,
                'interface reservation is not arming authorization')
            send_leases=True;spin(.15)
            self.assertTrue(driver._set_enabled(SimpleNamespace(data=True),SimpleNamespace()).success)
            publish([.01]*6);spin(.1)
            self.assertGreater(driver.commands_applied,0)
            a=driver.recovery_authority
            change(a.recovery)
            before=driver.commands_applied
            publish([.5]*6);spin(.1)
            self.assertEqual(driver.commands_applied,before)
            tx={'transaction_id':'tx1','command_epoch':'fresh-policy','prepared_after_ns':node.get_clock().now().nanoseconds,
                'epoch':3,'state_revision':'physical1','episode_id':'episode1',
                'deployment_id':'d1','approval_id':'approval1'}
            protocol('prepare',tx)
            self.assertTrue(gate.stage(gate.command_epoch,[.02]*6,node.get_clock().now().nanoseconds))
            protocol('commit',tx)
            self.assertIsNone(gate.take())
            change(a.nominal)
            self.assertFalse(a.output_allowed())
            protocol('authority_transferred',tx)
            command=gate.take();self.assertIsNotNone(command)
            publish(command);spin(.1)
            self.assertIsNotNone(driver.last_handback_command_ns)
            self.assertEqual(driver.last_handback_transaction,tx)
            send_leases=False;spin(1.)
            self.assertEqual(a.active,a.fallback);self.assertTrue(a.latched)
            send_leases=True;spin(.1)
            self.assertFalse(a.output_allowed(),'late heartbeat must not reopen retained fallback hold')
        finally:
            node.destroy_timer(timer);executor.shutdown()
            driver.destroy_node();node.destroy_node();rclpy.shutdown()


if __name__=='__main__':unittest.main()
