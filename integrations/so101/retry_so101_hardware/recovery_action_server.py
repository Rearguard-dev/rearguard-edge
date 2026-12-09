"""FJT adapter. Validation runs off-thread; only the follower timer touches motors."""
import time
from concurrent.futures import ThreadPoolExecutor
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.task import Future
from .execution_binding import resolve_execution_binding
from .recovery_trajectory import RecoveryTrajectory


class SerialRecoveryActionServer:
    def __init__(self, node, snapshot):
        self.node = node
        binding = resolve_execution_binding(snapshot)
        self.core = RecoveryTrajectory(binding)
        self.worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix='recovery-validation')
        self.validation = self.result = self.handle = None
        self.reserved = False
        self.cancelled = False
        self.last_ros_ns = -1
        self.server = ActionServer(node, FollowJointTrajectory,
            binding['recovery_adapters']['arm']['trajectory_action'],
            execute_callback=self.execute, goal_callback=self.goal, cancel_callback=self.cancel,
            callback_group=ReentrantCallbackGroup())

    def owns(self):
        a = self.node.recovery_authority
        return self.node._authority_ready() and a.active == a.recovery and not a.latched

    def goal(self, request):
        if (self.reserved or (self.validation is not None and not self.validation.done()) or
                not self.owns() or request.trajectory.joint_names != self.core.joints):
            return GoalResponse.REJECT
        if request.trajectory.header.stamp.sec or request.trajectory.header.stamp.nanosec:
            return GoalResponse.REJECT  # only immediate, causally checked starts
        if not 2 <= len(request.trajectory.points) <= 10000:
            return GoalResponse.REJECT
        if request.path_tolerance or request.goal_tolerance or request.goal_time_tolerance.sec or request.goal_time_tolerance.nanosec:
            return GoalResponse.REJECT
        self.reserved = True
        return GoalResponse.ACCEPT

    def cancel(self, handle):
        if self.handle is not None and handle.goal_id != self.handle.goal_id:
            return CancelResponse.REJECT
        self.cancelled = True
        self.core.cancel_requested = True
        return CancelResponse.ACCEPT

    async def execute(self, handle):
        self.handle = handle
        self.cancelled = handle.is_cancel_requested
        self.result = Future()
        try:
            points = [{'positions':list(p.positions),'velocities':list(p.velocities),
                       'accelerations':list(p.accelerations),
                       'time_s':p.time_from_start.sec+p.time_from_start.nanosec/1e9}
                      for p in handle.request.trajectory.points]
            self.validation = self.worker.submit(self.core.prepare,self.core.joints,points,list(self.node.last_state or []))
            status, reason = await self.result
            response = FollowJointTrajectory.Result()
            response.error_code = (response.SUCCESSFUL if status=='succeeded' else response.PATH_TOLERANCE_VIOLATED)
            response.error_string = reason
            if status=='succeeded':handle.succeed()
            elif status=='cancelled':handle.canceled()
            else:handle.abort()
            return response
        finally:
            # A cancelled validation can still be computing. Retain its future
            # so another goal cannot enqueue unbounded background work.
            self.result = self.handle = None
            self.reserved = False

    def finish(self, status, reason):
        if self.result is not None and not self.result.done():
            self.result.set_result((status,reason))

    def tick(self):
        """Called exclusively by the motor-I/O callback; return whether handled."""
        if self.handle is None or self.result is None or self.result.done():
            return False
        n = self.node
        stamp = n.get_clock().now().nanoseconds
        if self.last_ros_ns >= 0 and stamp < self.last_ros_ns:
            if self.owns():
                n._send_target(n.last_state,verify=True);n.hold_target=list(n.last_state)
            self.core.abort('ROS clock regressed');self.finish('failed','ROS clock regressed');return True
        self.last_ros_ns = stamp
        if not self.owns():
            self.core.abort('recovery authority or bus readiness lost')
            self.finish('failed',self.core.reason)
            return True
        if self.cancelled:
            n._send_target(n.last_state,verify=True)
            n.hold_target = list(n.last_state)
            self.core.cancel_requested = True
            self.core.cancelled_after_hold()
            self.finish('cancelled','verified measured hold')
            return True
        if self.core.status != 'running':
            if not self.validation.done():
                if n.hold_target is not None:n._send_target(n.hold_target)
                return True
            try:
                plan = self.validation.result()
                if not n.last_velocity or any(abs(v)>self.core.arm['stopped_velocity'] for v in n.last_velocity[:-1]):
                    raise ValueError('recovery must enter from a measured stopped state')
                self.core.begin(plan,list(n.last_state),time.monotonic(),prepared=True)
            except Exception as error:
                self.finish('failed',str(error)); return True
        target = self.core.sample(time.monotonic(),n.last_state,n.last_velocity,self.owns(),n.healthy)
        if target is None:
            n._send_target(n.last_state,verify=True);n.hold_target=list(n.last_state)
            self.finish('failed',self.core.reason);return True
        n._send_target(target,verify=True)
        n.hold_target = list(target)
        if self.core.status=='succeeded':self.finish('succeeded','measured goal reached and stopped')
        return True

    def fault(self, reason):
        self.core.abort(reason)
        self.finish('failed',reason)

    def close(self):
        self.fault('driver shutting down')
        self.server.destroy()
        self.worker.shutdown(wait=False,cancel_futures=True)
