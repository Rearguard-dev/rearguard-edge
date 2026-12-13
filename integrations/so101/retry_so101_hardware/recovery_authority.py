"""Exclusive serial-driver authority, exposed through controller-manager services.

This is a driver arbiter, not a ros2_control implementation or a motion planner.
Recovery owns bounded arm trajectories or measured hold; fallback retains hold. Returning nominal authority
requires the native transaction protocol; untagged/old policy commands are refused.
The host serializes every operation with motor I/O and clears its command cache
on transitions. It commits a switch only after establishing the measured hold.
"""
from __future__ import annotations

import copy
import json
import math
import re

from .units import JOINT_ORDER, JOINT_LIMITS_RAD
from .execution_binding import resolve_execution_binding


def finite_vector(values, lower, upper):
    return (isinstance(values, (list, tuple)) and len(values) == len(lower) and
            all(type(v) in (int, float) and math.isfinite(v) and lo <= v <= hi
                for v, lo, hi in zip(values, lower, upper)))


def protocol_json(data):
    def reject(value):
        raise ValueError('nonfinite protocol JSON')
    if not isinstance(data, str) or len(data) > 1024 * 1024:
        return None
    try:
        value = json.loads(data, parse_constant=reject)
        return value if isinstance(value, dict) else None
    except (ValueError, RecursionError):
        return None


class SerialRecoveryAuthority:
    def __init__(self, snapshot, freshness_s):
        self.binding_hash = snapshot['binding_hash']
        self.execution_hash = snapshot.get('execution_binding_hash')
        binding = resolve_execution_binding(snapshot)
        if (not re.fullmatch('[a-f0-9]{64}', self.binding_hash) or
                binding['joint_order'] != list(JOINT_ORDER) or
                binding['command_interface'] != 'position' or binding['clock'] != 'ros_system'):
            raise ValueError('SO101 position binding with system ROS clock required')
        self.manager = binding['controller_manager']['id']
        self.nominal = binding['nominal_controller']['id']
        self.recovery = binding['recovery_controller']['id']
        self.fallback = binding['fallback_controller']['id']
        self.controllers = (self.nominal, self.recovery, self.fallback)
        if (len(set(self.controllers)) != 3 or self.manager in self.controllers or
                any(not re.fullmatch('rearguard_[A-Za-z0-9_]+', name)
                    for name in (*self.controllers, self.manager))):
            raise ValueError('distinct namespaced authority identities required')
        env = binding['recovery_environment']
        self.provider = env['provider_id']
        self.request_topic, self.ack_topic = env['request_topic'], env['ack_topic']
        self.command_topic = binding['nominal_controller']['command_topic']
        if (type(env['schema_version']) is not int or env['schema_version'] != 1 or
                not isinstance(self.provider, str) or not self.provider or
                len({env['state_topic'], self.request_topic, self.ack_topic}) != 3 or
                any(not t.startswith('/rearguard/') or '//' in t
                    for t in (env['state_topic'], self.request_topic, self.ack_topic)) or
                not self.command_topic.startswith('/') or self.command_topic in
                (env['state_topic'], self.request_topic, self.ack_topic)):
            raise ValueError('distinct explicit authority protocol topics required')
        self.lower, self.upper = env['command_lower'], env['command_upper']
        if len(self.lower) != 6 or len(self.upper) != 6:
            raise ValueError('six nominal command limits required')
        for i, name in enumerate(JOINT_ORDER):
            lo, hi = JOINT_LIMITS_RAD[name]
            # The serial SDK accepts 0..100 for the tool; it cannot represent
            # the negative URDF gripper range as a physical goal.
            if name == 'gripper':
                lo = 0.
            a, b = self.lower[i], self.upper[i]
            if (type(a) not in (int, float) or type(b) not in (int, float) or
                    not math.isfinite(a) or not math.isfinite(b) or not lo <= a < b <= hi):
                raise ValueError('authority command limits exceed serial-driver range')
        self.max_start_delta = env['max_start_delta']
        if (type(self.max_start_delta) not in (int, float) or
                not math.isfinite(self.max_start_delta) or not 0 < self.max_start_delta <= .25):
            raise ValueError('bounded handback start delta required')
        if not math.isfinite(freshness_s) or freshness_s <= 0:
            raise ValueError('positive authority freshness required')
        self.max_age_ns = int(freshness_s * 1e9)
        self.claims = [name + '/position' for name in JOINT_ORDER]
        self.active = self.nominal
        self.command_epoch = 'initial'
        self.active_after_ns = 0
        self.transaction = None
        self.committed = self.transferred = False
        self.retired = set()
        self.latched = False

    def valid(self, command):
        return finite_vector(command, self.lower, self.upper)

    def fresh(self, stamp, now_ns):
        return (type(stamp) is int and 0 <= stamp <= now_ns and
                now_ns - stamp <= self.max_age_ns)

    def invalidate(self, now_ns):
        if self.transaction:
            self.retired.add(self.transaction['transaction_id'])
        self.transaction = None
        self.committed = self.transferred = False
        self.active_after_ns = now_ns
        self.latched = True

    def disarm(self,now_ns,restart_nominal=True):
        # A normal nominal stop permits a fresh policy process/model switch.
        # Cancellation, unfinished transfer and fallback retain their latch.
        clean_nominal = restart_nominal and self.output_allowed()
        self.invalidate(now_ns)
        if clean_nominal:
            self.command_epoch = 'initial'
            self.latched = False

    def protocol(self, value, now_ns):
        """Consume coordinator messages. Return true when caches must be cleared."""
        if (not isinstance(value, dict) or type(value.get('schema_version')) is not int or
                value['schema_version'] != 1 or value.get('binding_hash') != self.binding_hash or
                (self.execution_hash is not None and value.get('execution_binding_hash') != self.execution_hash)):
            return False
        tx, kind = value.get('transaction'), value.get('kind')
        if kind == 'cancel' and (tx is None or tx == self.transaction):
            self.invalidate(now_ns)
            return True
        if kind == 'prepare':
            if not isinstance(tx, dict) or self.active != self.recovery:
                return False
            identifier, epoch = tx.get('transaction_id'), tx.get('command_epoch')
            if (not isinstance(identifier, str) or not identifier or
                    not isinstance(epoch, str) or not epoch or
                    identifier in self.retired or len(self.retired) >= 4096 or
                    tx == self.transaction or type(tx.get('epoch')) is not int or
                    not self.fresh(tx.get('prepared_after_ns'), now_ns) or
                    tx['prepared_after_ns'] < self.active_after_ns):
                return False
            if self.transaction:
                self.retired.add(self.transaction['transaction_id'])
            self.transaction = copy.deepcopy(tx)
            self.command_epoch = epoch
            self.committed = self.transferred = False
            return True
        if self.transaction is None or tx != self.transaction:
            return False
        if kind == 'commit' and self.active in (self.recovery, self.nominal):
            self.committed = True
        elif kind == 'authority_transferred' and self.active == self.nominal and self.committed:
            self.transferred = True
            self.latched = False
        return False

    def switch_target(self, activate, deactivate, strictness, positions, now_ns):
        """Validate an atomic switch; the caller must first verify driver health."""
        if (strictness != 2 or len(activate) > 1 or len(set(deactivate)) != len(deactivate) or
                any(name not in self.controllers for name in (*activate, *deactivate)) or
                any(name != self.active for name in deactivate)):
            return None
        target = activate[0] if activate else self.active
        if target in deactivate or (target != self.active and self.active not in deactivate):
            return None
        if not self.valid(positions):
            return None
        if target == self.nominal and target != self.active:
            # Ownership can transfer before the commit subscription callback
            # runs. The driver retains measured hold until commit AND transfer.
            # Candidate validation remains with the native coordinator.
            if self.latched or self.transaction is None:
                return None
        return target

    def switched(self, target, now_ns):
        """Commit only after the driver has sent and verified its measured hold."""
        self.active = target
        self.active_after_ns = now_ns
        if target != self.nominal:
            if self.transaction:
                self.retired.add(self.transaction['transaction_id'])
            self.transaction = None
            self.committed = self.transferred = False
            # A new recovery can prepare a new transaction; fallback stays held.
            self.latched = target == self.fallback

    def accept_command(self, command, metadata, now_ns):
        if (self.active != self.nominal or self.latched or not self.valid(command) or
                not isinstance(metadata, dict) or metadata.get('schema_version') != 1 or
                type(metadata.get('schema_version')) is not int or
                metadata.get('binding_hash') != self.binding_hash or
                (self.execution_hash is not None and metadata.get('execution_binding_hash') != self.execution_hash) or
                metadata.get('command_epoch') != self.command_epoch or
                not self.fresh(metadata.get('t_ns'), now_ns) or
                metadata['t_ns'] < self.active_after_ns):
            return False
        return True

    def output_allowed(self):
        # A fresh packet may be queued before this driver's transfer callback.
        # It stays behind this gate until the transaction is committed/released.
        return (self.active == self.nominal and not self.latched and
                (self.transaction is None or (self.committed and self.transferred)))
