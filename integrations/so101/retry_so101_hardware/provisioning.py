"""Deterministic SO101 control wiring, independent of failure examples or VLAs.

Bootstrap wiring exposes services while disarmed. A qualified workcell supplies
the physical model and facts sources; absence never creates ready predicates.
"""
import copy
import json
import math
import os
from pathlib import Path
import hashlib
from .workcell_state import scene_revision

from .execution_binding import digest
from .units import JOINT_ORDER, JOINT_LIMITS_RAD


def planning_scene_from_dict(value):
    """Restore ROS scalar-byte fields lost by JSON's string representation."""
    from moveit_msgs.msg import PlanningScene
    from rosidl_runtime_py.set_message import set_message_fields
    from rosidl_runtime_py.utilities import get_message

    def restore(message, values):
        result={};types=message.get_fields_and_field_types()
        for key,item in values.items():
            field=getattr(message,key);kind=types[key]
            if isinstance(field,bytes):
                result[key]=item.encode('latin1') if isinstance(item,str) else bytes([item]) if isinstance(item,int) else item
            elif isinstance(item,dict) and hasattr(field,'get_fields_and_field_types'):
                result[key]=restore(field,item)
            elif isinstance(item,list) and '/' in kind:
                nested=kind.removeprefix('sequence<').split(',')[0].rstrip('>').split('[')[0]
                if nested.count('/')==1:
                    package,name=nested.split('/');nested=package+'/msg/'+name
                cls=get_message(nested)
                result[key]=[restore(cls(),entry) for entry in item]
            else:result[key]=item
        return result

    message=PlanningScene();set_message_fields(message,restore(message,value));return message


def calibrated_limits(calibration):
    lower, upper = [], []
    if set(calibration) != set(JOINT_ORDER):
        raise ValueError('SO101 calibration must cover the exact six driver joints')
    for name in JOINT_ORDER:
        entry = calibration[name]
        if any(type(entry.get(key)) is not int for key in ('id', 'drive_mode', 'homing_offset', 'range_min', 'range_max')):
            raise ValueError('complete integer encoder calibration required')
        span = entry['range_max'] - entry['range_min']
        if not 0 < span <= 4095:
            raise ValueError('invalid calibrated encoder travel')
        lo, hi = JOINT_LIMITS_RAD[name]
        if name == 'gripper':
            lo = max(lo, 0.)
        else:
            half_span = span * math.pi / 4095
            lo, hi = max(lo, -half_span), min(hi, half_span)
        lower.append(lo); upper.append(hi)
    return lower, upper


def site_path():
    return Path(os.environ.get('XDG_CONFIG_HOME', Path.home()/'.config'))/'rearguard/workcells/so101.json'


def bootstrap_snapshot(receipt, calibration, site=None, description=None):
    binding = receipt['binding']
    if (binding.get('robot') != 'so101' or binding.get('joint_order') != list(JOINT_ORDER) or
            binding.get('command_interface') != 'position' or binding.get('clock') != 'ros_system' or
            digest(binding) != receipt['binding_hash']):
        raise ValueError('bootstrap requires this SO101 observation binding')
    lower, upper = calibrated_limits(calibration)
    root = '/rearguard/so101'
    claims = [name+'/position' for name in JOINT_ORDER]
    arm = {'joint_order': list(JOINT_ORDER[:-1]), 'resource': 'arm', 'units': 'rad',
        'lower': lower[:-1], 'upper': upper[:-1],
        # Conservative operating defaults, never represented as motor ratings.
        'velocity': [.25]*5, 'acceleration': [.5]*5,
        'start_tolerance': .05, 'goal_tolerance': .03, 'stopped_velocity': .05,
        'checkpoints': {}, 'trajectory_action': '/rearguard_so101_recovery/follow_joint_trajectory'}
    environment = {'schema_version': 1, 'provider_id': 'rearguard_so101_workcell',
        'state_topic': root+'/state', 'request_topic': root+'/request', 'ack_topic': root+'/ack',
        'predicate_ids': ['recovery_entry', 'recovery_stage_complete', 'physical_ready', 'incident_cleared'],
        'resources': {'arm': {'controller_id': 'rearguard_so101_recovery', 'claimed_interfaces': claims}},
        'command_lower': lower, 'command_upper': upper, 'max_start_delta': .1,
        'calibration_sha256': digest(calibration)}
    adapters = {'schema_version': 1, 'robot_family': 'so101', 'robot_model': 'so101', 'arm': arm}
    if site is None and description is not None:
        adapters['history'] = {'mode':'bounded_measured', 'max_excursion_rad':.5, 'max_duration_s':30.}
        environment['workcell'] = {'schema_version':1, 'facts_mode':'bounded_measured',
            'robot_description':description, 'workspace_collision_checked':False}
    if site is not None:
        if site.get('schema_version') != 1 or site.get('robot') != 'so101':
            raise ValueError('SO101 workcell configuration required')
        if site.get('calibration_sha256') != digest(calibration):
            raise ValueError('workcell qualification uses a different calibration')
        qualification = site['qualification']
        if qualification.get('scope') != 'physical_workcell' or not str(qualification.get('reviewer', '')).strip():
            raise ValueError('initial physical workcell qualification is missing')
        for key in ('robot_model_sha256', 'world_sha256'):
            if not isinstance(qualification.get(key), str) or len(qualification[key]) != 64:
                raise ValueError('qualified robot and workspace identities required')
        limits = site['motion_limits']
        for key in ('velocity', 'acceleration'):
            values = limits[key]
            if (not isinstance(values, list) or len(values) != 5 or
                    any(type(v) not in (int,float) or not math.isfinite(v) or not 0 < v <= arm[key][i]
                        for i,v in enumerate(values))):
                raise ValueError('qualified motion limits exceed installed conservative limits')
            arm[key] = list(values)
        workcell = copy.deepcopy(site['workcell'])
        if workcell.get('schema_version') != 1 or not workcell.get('facts_topic','').startswith('/rearguard/'):
            raise ValueError('qualified ROS workcell facts source required')
        environment['workcell'] = workcell
        planner = workcell['planner']
        parameters = Path(planner['parameters_file']).expanduser().resolve(strict=True)
        if hashlib.sha256(parameters.read_bytes()).hexdigest() != planner['sha256']:
            raise ValueError('qualified planning parameters changed')
        robot = Path(site['robot_model']['path']).expanduser().resolve(strict=True)
        world = Path(site['world']['path']).expanduser().resolve(strict=True)
        if hashlib.sha256(robot.read_bytes()).hexdigest() != qualification['robot_model_sha256']:
            raise ValueError('qualified robot geometry changed')
        if hashlib.sha256(world.read_bytes()).hexdigest() != qualification['world_sha256']:
            raise ValueError('qualified workspace geometry changed')
        import yaml
        document=yaml.safe_load(parameters.read_text())
        node=document.get('rearguard_so101_planning',document.get('/**',{}))
        if node.get('ros__parameters',{}).get('robot_description') != robot.read_text():
            raise ValueError('planner robot description differs from qualified geometry')
        if workcell.get('facts_mode') == 'scene_validity':
            scene = json.loads(world.read_text())
            if not scene.get('world', {}).get('collision_objects'):
                raise ValueError('an explicitly modelled workspace is required')
            payloads = {item['object']['id'] for item in scene.get('robot_state', {}).get('attached_collision_objects', [])}
            if not workcell.get('payload_attachment_ids') or not set(workcell['payload_attachment_ids']).issubset(payloads):
                raise ValueError('conservative payload geometry is missing from the workspace model')
            # Normalize default message fields exactly as the live ROS service.
            try:
                from rosidl_runtime_py.convert import message_to_ordereddict
                scene=message_to_ordereddict(planning_scene_from_dict(scene))
            except ImportError:
                pass  # pure configuration tests; the installed ROS runtime normalizes
            workcell['expected_scene_revision']=scene_revision(scene)
            workcell['scene_file']=str(world);workcell['scene_sha256']=qualification['world_sha256']
            workcell.setdefault('scene_apply_service','/rearguard/so101/apply_planning_scene')
        adapters['moveit'] = copy.deepcopy(site['moveit'])
    execution = {'schema_version': 1,
        'controller_manager': {'id': 'rearguard_so101_manager'},
        'nominal_controller': {'id': 'rearguard_so101_nominal', 'command_topic': root+'/nominal_commands'},
        'recovery_controller': {'id': 'rearguard_so101_recovery'},
        'fallback_controller': {'id': 'rearguard_so101_hold'},
        'recovery_adapters': adapters, 'recovery_environment': environment}
    return {'binding': copy.deepcopy(binding), 'binding_hash': receipt['binding_hash'],
        'execution_binding': execution, 'execution_binding_hash': digest(execution),
        'managed_installation': {'profile_id': receipt['profile_id'], 'deployments': receipt.get('deployments', {})},
        'managed_bootstrap': True}


def provision(receipt, calibration, *, path=None):
    path = Path(path) if path is not None else site_path()
    site = json.loads(path.read_text()) if path.is_file() else None
    from rearguard_robot_descriptions import fetch
    description = fetch('so101',receipt.get('robot_description_requirement'))
    snapshot = bootstrap_snapshot(receipt, calibration, site, description)
    result = {'schema_version': 1, 'kind': 'so101_control_provisioning',
        'profile_id': receipt['profile_id'], 'binding_hash': receipt['binding_hash'],
        'snapshot': snapshot, 'calibration': calibration, 'ready_for_routes': True, 'blockers': [], 'robot_description':description}
    if site is None:
        result['installation_kind']='bounded_measured'
        result['site_config_sha256']=digest(snapshot['execution_binding'])
        result['qualification']={'scope':'bounded_controller_limits','source':'installed_embodiment_adapter'}
    else:
        result['site_config_path'] = str(path.resolve())
        result['site_config_sha256'] = hashlib.sha256(path.read_bytes()).hexdigest()
        result['qualification'] = site['qualification']
    return result


def publish_provisioning(value):
    # Only installation state is written. Never modify a source checkout.
    root = Path(os.environ.get('XDG_STATE_HOME', Path.home()/'.local/state'))/'rearguard/service'
    root.mkdir(parents=True, exist_ok=True)
    path = root/'control-provisioning.json'
    encoded = json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)+'\n'
    if path.is_file() and path.read_text() == encoded:
        return
    temporary = path.with_suffix('.tmp')
    temporary.write_text(encoded);temporary.chmod(0o600);temporary.replace(path)


def geometric_facts(core, driver, validity, scene_message, now, receipt):
    """Independent facts for qualified collision-checked, free-space arm motion.

    No force/contact task is supported here. The scene must include a qualified
    conservative payload even when the real tool is empty.
    """
    config = core.env['workcell']
    if (config.get('facts_mode') != 'scene_validity' or core.epoch is None or core.measured is None or
            validity is None or scene_message is None or core.scene != config.get('expected_scene_revision') or
            not 0 <= now-core.measured[0] <= core.age or not 0 <= receipt-validity['received'] <= core.age or
            validity['scene'] != core.scene or validity['joint_stamp'] > core.measured[0]):
        return None
    if not 0 <= now-validity['joint_stamp'] <= core.age:
        return None
    attached = {item.object.id for item in scene_message.robot_state.attached_collision_objects}
    required = config.get('payload_attachment_ids', [])
    if not required or not set(required).issubset(attached):
        return None
    valid = validity['valid'] is True
    stopped = all(abs(core.measured[2][core.joints.index(j)]) <= core.arm['stopped_velocity']
                  for j in core.arm['joint_order'])
    server = driver.recovery_action_server
    no_goal = (server is not None and not server.reserved and server.handle is None and
               (server.validation is None or server.validation.done()))
    authority = driver.recovery_authority
    nominal = (authority.active == authority.nominal and not authority.latched and
               not driver.first_handback_command)
    predicates = {'recovery_entry': valid and driver.healthy,
        'recovery_stage_complete': valid and stopped and no_goal,
        'physical_ready': valid and stopped and no_goal,
        'incident_cleared': valid and nominal}
    return {'schema_version': 1, 'provider_id': core.env['provider_id'],
        'binding_hash': core.snapshot['binding_hash'], 'execution_binding_hash': core.snapshot['execution_binding_hash'],
        'epoch': core.epoch, 't_ns': now, 'scene_revision': core.scene,
        'state_revision': digest([core.scene, valid, authority.command_epoch]),
        'disengaged': valid, 'payload_modelled': True,
        'predicates': {key: {'observable': True, 'satisfied': predicates[key]} for key in core.env['predicate_ids']}}
