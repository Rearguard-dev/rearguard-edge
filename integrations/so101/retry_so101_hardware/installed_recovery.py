"""Read the installed harness's approved topology; no source or workflow writes."""
import json
import math
import os
from pathlib import Path
import time

from .execution_binding import resolve_execution_binding, digest
from .units import JOINT_ORDER, JOINT_LIMITS_RAD

LEASE_TOPIC = '/rearguard/enforcement/lease'


def installation_path():
    root = Path(os.environ.get('XDG_STATE_HOME', Path.home()/'.local/state'))
    return root/'rearguard/service/recovery-installation.json'


def installed_snapshot(explicit='', *, path=None, now_ns=None, domain=None, require_online=False):
    """Shadow is explicit profile state. Missing/stale online setup never falls back.

    Absence of the installation receipt supports standalone development drivers.
    A packaged installation creates the receipt before the driver is used.
    """
    path = Path(path) if path is not None else installation_path()
    selected = None
    managed = (Path(__file__).resolve().parents[1]/'managed-runtime.json').is_file()
    if managed and not path.exists():
        raise RuntimeError('Installed recovery state is missing; start the installed Rearguard service and connect the profile')
    if path.exists():
        value = json.loads(path.read_text())
        now = time.time_ns() if now_ns is None else now_ns
        if (type(value.get('schema_version')) is not int or value['schema_version'] != 1 or value.get('kind') != 'recovery_installation' or
                type(value.get('updated_wall_ns')) is not int or
                not 0 <= now-value['updated_wall_ns'] <= 10_000_000_000):
            raise RuntimeError('Installed recovery state is stale; start/restart the installed Rearguard service')
        wanted_domain = int(os.environ.get('ROS_DOMAIN_ID','0')) if domain is None else domain
        if value.get('domain_id') != wanted_domain:
            raise RuntimeError('Installed Rearguard recovery uses a different ROS domain')
        if value.get('status') == 'blocked':
            raise RuntimeError('Online recovery is not installed: ' + '; '.join(value.get('blockers',[])))
        if value.get('status') == 'installed':
            selected = value['snapshot']
            resolve_execution_binding(selected)
            if selected.get('managed_installation') != {
                    'profile_id':value['profile_id'], 'deployments':value['deployments']}:
                raise ValueError('Installed recovery identity differs')
        elif value.get('status') != 'shadow':
            raise ValueError('Unknown installed recovery state')
    if require_online and selected is None:
        raise RuntimeError('No approved online recovery is installed. Online selection alone does not install a recovery. Complete recovery validation and deployment; --allow-shadow is for deliberate detection-only trials')
    if explicit:
        if managed and selected is None:
            raise RuntimeError('The installed driver requires an approved online recovery; an explicit file cannot activate a draft')
        supplied = json.loads(Path(explicit).read_text())
        resolve_execution_binding(supplied)
        if selected is not None and any(supplied.get(k) != selected.get(k)
                for k in ('binding_hash','execution_binding_hash')):
            raise ValueError('Explicit recovery binding conflicts with installed online recovery')
        # An explicit file cannot remove the mandatory observer watchdog.
        return selected if selected is not None else supplied
    return selected


def verify_calibration(snapshot,calibration):
    binding = resolve_execution_binding(snapshot)
    env = binding['recovery_environment']
    expected = env.get('calibration_sha256')
    if expected is None and 'managed_installation' not in snapshot:
        return  # legacy development fixture; installed runtime always pins calibration
    if not isinstance(expected,str) or len(expected) != 64 or digest(calibration) != expected:
        raise ValueError('SO101 calibration differs from the approved recovery workcell; recommission before arming')
    if binding['joint_order'] != list(JOINT_ORDER):
        raise ValueError('approved recovery joint order differs')
    for i,name in enumerate(JOINT_ORDER):
        values = calibration[name]
        if any(type(values.get(key)) is not int for key in ('id','drive_mode','homing_offset','range_min','range_max')):
            raise ValueError('complete calibrated encoder mapping required')
        span = values['range_max']-values['range_min']
        if not 0 < span <= 4095:
            raise ValueError('invalid calibrated encoder travel')
        lo,hi = JOINT_LIMITS_RAD[name]
        if name != 'gripper':
            half_span = span*math.pi/4095
            lo,hi = max(lo,-half_span),min(hi,half_span)
        else:
            lo = max(lo,0.)
        if env['command_lower'][i] < lo-1e-9 or env['command_upper'][i] > hi+1e-9:
            raise ValueError('approved recovery command limits exceed calibrated travel')


class EnforcementLease:
    """Independent motor-output watchdog. A new observer cannot inherit a lease."""
    def __init__(self, snapshot, max_age_s=.75):
        self.identity = snapshot['managed_installation']
        self.binding_hash = snapshot['binding_hash']
        self.execution_hash = snapshot['execution_binding_hash']
        self.age_ns = int(max_age_s*1e9)
        self.last = self.received = None
        self.observer = None
        self.conflict_until = -1

    def receive(self, value, now_ns, monotonic_ns):
        try:
            if (type(value.get('schema_version')) is not int or value['schema_version'] != 1 or value.get('kind') != 'enforcement_lease' or
                    value.get('binding_hash') != self.binding_hash or
                    value.get('execution_binding_hash') != self.execution_hash or
                    value.get('profile_id') != self.identity['profile_id'] or
                    value.get('deployments') != self.identity['deployments'] or
                    type(value.get('t_ns')) is not int or
                    not 0 <= now_ns-value['t_ns'] <= self.age_ns or
                    not isinstance(value.get('observer_id'),str) or not value['observer_id']):
                return False
            if (self.last is not None and value['observer_id'] == self.observer and
                    value['t_ns'] <= self.last['t_ns']):
                return False  # replay/duplicate never refreshes receipt freshness
            if self.observer is not None and value['observer_id'] != self.observer:
                # Restarting/split-brain observers require a driver restart.
                self.conflict_until = math.inf
                return False
            self.observer = value['observer_id']
            self.last, self.received = dict(value), monotonic_ns
            return True
        except (KeyError,TypeError,ValueError):
            return False

    def ready(self, now_ns, monotonic_ns):
        return (self.last is not None and self.last.get('ready') is True and
                monotonic_ns > self.conflict_until and
                0 <= now_ns-self.last['t_ns'] <= self.age_ns and
                0 <= monotonic_ns-self.received <= self.age_ns)

    def can_arm(self,now_ns,monotonic_ns):
        return self.ready(now_ns,monotonic_ns) and self.last.get('entry_ready') is True
