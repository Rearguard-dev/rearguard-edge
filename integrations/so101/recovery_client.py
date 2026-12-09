"""Policy output gate for the native recovery transaction protocol.

This client does not grant controller ownership or assert workcell readiness.
Its caller must serialize handle/stage/submit/take with command publication.
"""
from __future__ import annotations

import copy
import math
import re


class RecoveryClientGate:
    def __init__(self, snapshot):
        self.binding_hash = snapshot['binding_hash']
        self.execution_hash = snapshot.get('execution_binding_hash')
        if not re.fullmatch(r'[a-f0-9]{64}', self.binding_hash):
            raise ValueError('recovery binding digest required')
        binding = snapshot['binding']
        if 'execution_binding' in snapshot:
            from retry_so101_hardware.execution_binding import resolve_execution_binding
            binding = resolve_execution_binding(snapshot)
        env = binding['recovery_environment']
        if type(env['schema_version']) is not int or env['schema_version'] != 1 or binding['command_interface'] != 'position':
            raise ValueError('unsupported recovery client binding')
        self.provider = env['provider_id']
        self.request_topic, self.ack_topic = env['request_topic'], env['ack_topic']
        self.command_topic = binding['nominal_controller']['command_topic']
        topics = [env['state_topic'], self.request_topic, self.ack_topic]
        if (not isinstance(self.provider, str) or not self.provider or
                len(set(topics)) != 3 or
                any(not isinstance(t, str) or not t.startswith('/rearguard/') or '//' in t for t in topics) or
                not isinstance(self.command_topic, str) or not self.command_topic.startswith('/') or
                self.command_topic in topics):
            raise ValueError('explicit recovery provider and distinct protocol topics required')
        self.lower, self.upper = env['command_lower'], env['command_upper']
        if (not self.lower or len(self.lower) != len(self.upper) or
                len(self.lower) != len(binding['joint_order']) or
                any(type(a) not in (int, float) or type(b) not in (int, float) or
                    not math.isfinite(a) or not math.isfinite(b) or a >= b
                    for a, b in zip(self.lower, self.upper))):
            raise ValueError('finite recovery command limits required')
        self.command_epoch = 'initial'
        self.blocked = False
        self.transaction = None
        self.candidate = None
        self.pending = None
        self.committed = False
        self.retired = set()

    def valid_command(self, command):
        return (isinstance(command, list) and len(command) == len(self.lower) and
                all(type(v) in (int, float) and math.isfinite(v) and a <= v <= b
                    for v, a, b in zip(command, self.lower, self.upper)))

    def abort(self):
        if self.transaction:
            self.retired.add(self.transaction['transaction_id'])
        self.blocked = True
        self.committed = False
        self.transaction = self.candidate = self.pending = None

    def handle(self, request):
        """Return true only for a new prepare that requires queue invalidation."""
        if (not isinstance(request, dict) or type(request.get('schema_version')) is not int or
                request['schema_version'] != 1 or request.get('binding_hash') != self.binding_hash or
                (self.execution_hash is not None and request.get('execution_binding_hash') != self.execution_hash)):
            return False
        transaction = request.get('transaction')
        kind = request.get('kind')
        if kind == 'cancel':
            if transaction is None or transaction == self.transaction:
                self.abort()
            return False
        if kind == 'prepare':
            if not isinstance(transaction, dict):
                return False
            identifier, epoch = transaction.get('transaction_id'), transaction.get('command_epoch')
            if (not isinstance(identifier, str) or not identifier or
                    not isinstance(epoch, str) or not epoch or
                    identifier in self.retired or len(self.retired) >= 4096 or
                    transaction == self.transaction or
                    type(transaction.get('prepared_after_ns')) is not int or
                    transaction['prepared_after_ns'] < 0 or
                    type(transaction.get('epoch')) is not int):
                return False
            if self.transaction:
                self.retired.add(self.transaction['transaction_id'])
            self.transaction = copy.deepcopy(transaction)
            self.command_epoch = epoch
            self.blocked = True
            self.committed = False
            self.candidate = self.pending = None
            return True
        if self.transaction is None or transaction != self.transaction or self.candidate is None:
            return False
        if kind == 'commit' and self.blocked:
            self.committed = True
        if kind == 'authority_transferred' and self.committed and self.blocked:
            self.blocked = False
            self.pending = self.candidate.copy()
            self.retired.add(self.transaction['transaction_id'])
        return False

    def stage(self, epoch, command, observation_ns):
        if (not self.blocked or self.transaction is None or epoch != self.command_epoch or
                not self.valid_command(command) or
                observation_ns < self.transaction['prepared_after_ns']):
            return False
        if self.committed:
            return command == self.candidate
        self.candidate = command.copy()
        return True

    def acknowledgement(self, now_ns):
        if self.transaction is None or self.candidate is None or not self.blocked:
            return None
        return dict(binding_hash=self.binding_hash, provider_id=self.provider,
                    **({'execution_binding_hash':self.execution_hash} if self.execution_hash is not None else {}),
                    epoch=self.transaction['epoch'], t_ns=now_ns,
                    transaction=copy.deepcopy(self.transaction), phase='staged',
                    queue_invalidated=True, command=self.candidate.copy())

    def submit(self, epoch, command):
        if self.blocked or epoch != self.command_epoch or not self.valid_command(command):
            return False
        self.pending = command.copy()
        return True

    def take(self):
        if self.blocked:
            return None
        value, self.pending = self.pending, None
        return value
