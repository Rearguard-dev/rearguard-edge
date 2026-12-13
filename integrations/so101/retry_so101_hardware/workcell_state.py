"""Measured workcell protocol core. Unknown physical facts remain unknown."""
import copy
import hashlib
import json
import math

from .execution_binding import resolve_execution_binding


def scene_revision(scene):
    # Moving joint positions and source timestamps are not scene geometry.
    value = copy.deepcopy(scene)
    state = value.get('robot_state',{})
    geometry = {key:value.get(key) for key in ('name','robot_model_name','world',
        'fixed_frame_transforms','allowed_collision_matrix','link_padding','link_scale')}
    geometry['attached_collision_objects'] = state.get('attached_collision_objects',[])

    def remove_stamps(item):
        if isinstance(item,dict):
            return {k:remove_stamps(v) for k,v in item.items() if k != 'stamp'}
        if isinstance(item,list):
            return [remove_stamps(v) for v in item]
        return item
    return hashlib.sha256(json.dumps(remove_stamps(geometry),sort_keys=True,
        separators=(',',':'),allow_nan=False).encode()).hexdigest()


class WorkcellState:
    def __init__(self,snapshot):
        self.snapshot = snapshot
        binding = resolve_execution_binding(snapshot)
        self.env = binding['recovery_environment']
        self.arm = binding['recovery_adapters']['arm']
        config = self.env['workcell']
        if (type(config.get('schema_version')) is not int or config['schema_version'] != 1 or
                not config.get('facts_topic','').startswith('/rearguard/') or
                not config.get('planning_scene_service','').startswith('/') or
                config['facts_topic'] in (self.env['state_topic'],self.env['request_topic'],self.env['ack_topic'])):
            raise ValueError('distinct qualified workcell facts and planning-scene endpoints required')
        self.joints = binding['joint_order']
        self.epoch = None
        self.context_at = self.facts_at = self.joints_at = self.scene_at = None
        self.facts = self.measured = self.scene = None
        self.age = 100_000_000  # matches the native history recipe

    def identity(self,value):
        return (type(value.get('schema_version')) is int and value['schema_version'] == 1 and
            value.get('binding_hash') == self.snapshot['binding_hash'] and
            value.get('execution_binding_hash') == self.snapshot.get('execution_binding_hash') and
            value.get('provider_id') == self.env['provider_id'])

    def context(self,value,now,receipt):
        if (not self.identity(value) or value.get('kind') != 'observation_context' or
                type(value.get('epoch')) is not int or type(value.get('t_ns')) is not int or
                not 0 <= now-value['t_ns'] <= 2_000_000_000):
            return False
        if self.epoch != value['epoch']:
            self.facts = None
        self.epoch,self.context_at = value['epoch'],receipt
        return True

    def receive_facts(self,value,now,receipt):
        if (not self.identity(value) or type(value.get('epoch')) is not int or value.get('epoch') != self.epoch or
                type(value.get('t_ns')) is not int or not 0 <= now-value['t_ns'] <= self.age or
                not isinstance(value.get('state_revision'),str) or not value['state_revision'] or
                not isinstance(value.get('scene_revision'),str) or not value['scene_revision']):
            return False
        if self.facts is not None and value['t_ns'] <= self.facts['t_ns']:
            return False
        for key in ('disengaged','payload_modelled'):
            if type(value.get(key)) is not bool:
                return False
        predicates = value.get('predicates',{})
        for key in self.env['predicate_ids']:
            fact = predicates.get(key,{})
            if type(fact.get('observable')) is not bool or type(fact.get('satisfied')) is not bool:
                return False
        self.facts,self.facts_at = copy.deepcopy(value),receipt
        return True

    def joint_state(self,names,positions,velocities,stamp,now,receipt):
        if (len(names) != len(set(names)) or len(names) != len(positions) or len(names) != len(velocities) or
                not set(self.joints).issubset(names) or not 0 <= now-stamp <= self.age or
                not all(math.isfinite(v) for v in (*positions,*velocities))):
            self.measured = None
            return False
        ordered = [names.index(joint) for joint in self.joints]
        self.measured = (stamp,[positions[i] for i in ordered],[velocities[i] for i in ordered])
        self.joints_at = receipt
        return True

    def planning_scene(self,scene,receipt):
        self.scene,self.scene_at = scene_revision(scene),receipt

    def state(self,now,receipt):
        if (self.epoch is None or self.context_at is None or
                not 0 <= receipt-self.context_at <= 2_000_000_000 or
                self.facts is None or self.measured is None or self.scene is None or
                any(t is None or not 0 <= receipt-t <= self.age
                    for t in (self.facts_at,self.joints_at,self.scene_at)) or
                not 0 <= now-self.facts['t_ns'] <= self.age or
                not 0 <= now-self.measured[0] <= self.age or self.facts['scene_revision'] != self.scene):
            return None
        positions,velocities = self.measured[1:]
        if any(not lo <= q <= hi for q,lo,hi in zip(positions,
                self.env['command_lower'],self.env['command_upper'])):
            return None
        stopped = all(abs(velocities[self.joints.index(j)]) <= self.arm['stopped_velocity']
            for j in self.arm['joint_order'])
        result = {k:copy.deepcopy(self.facts[k]) for k in ('provider_id','binding_hash',
            'execution_binding_hash','epoch','t_ns','state_revision','scene_revision',
            'disengaged','payload_modelled','predicates')}
        result['schema_version'] = 1
        result['quiescent'] = stopped
        # Completion/readiness can never be asserted while the measured arm moves.
        if not stopped:
            for key in ('recovery_stage_complete','physical_ready'):
                if key in result['predicates']:
                    result['predicates'][key]['satisfied'] = False
        return result
