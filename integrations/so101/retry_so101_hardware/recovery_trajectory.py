"""Bounded recovery trajectories; the follower's timer remains the serial owner.

Accepts the five arm axes only. The gripper is held at its measured entry state.
No ROS or motor SDK dependency, so the exact execution checks can run in tests.
"""
import bisect
import math
import numpy as np


def coefficients(a, b, joint):
    h = b['time_s'] - a['time_s']
    c0, c1, c2 = a['positions'][joint], a['velocities'][joint]*h, a['accelerations'][joint]*h*h/2
    d0 = b['positions'][joint]-c0-c1-c2
    d1 = b['velocities'][joint]*h-c1-2*c2
    d2 = b['accelerations'][joint]*h*h-2*c2
    return np.array([c0,c1,c2,10*d0-4*d1+d2/2,-15*d0+7*d1-d2,6*d0-3*d1+d2/2])


def extrema(poly):
    derivative = np.polynomial.polynomial.polyder(poly)
    roots = np.polynomial.polynomial.polyroots(derivative)
    samples = [0.,1.] + [float(z.real) for z in roots if abs(z.imag)<1e-8 and 0<z.real<1]
    return [float(np.polynomial.polynomial.polyval(x,poly)) for x in samples]


def numbers(values, count):
    return (isinstance(values, (list, tuple)) and len(values) == count and
            all(type(v) in (int, float) and math.isfinite(v) for v in values))


class RecoveryTrajectory:
    def __init__(self, binding):
        self.arm = binding['recovery_adapters']['arm']
        self.joints = self.arm['joint_order']
        if self.joints != binding['joint_order'][:-1] or binding['joint_order'][-1] != 'gripper':
            raise ValueError('recovery trajectory must control only the ordered arm axes')
        n = len(self.joints)
        for key in ('lower', 'upper', 'velocity', 'acceleration'):
            if not numbers(self.arm[key], n):
                raise ValueError('finite arm limits required')
        if any(lo >= hi or v <= 0 or a <= 0 for lo, hi, v, a in zip(
                self.arm['lower'], self.arm['upper'], self.arm['velocity'], self.arm['acceleration'])):
            raise ValueError('invalid arm limits')
        self.points = None
        self.status = 'idle'
        self.reason = ''
        self.cancel_requested = False
        self.started = self.deadline = self.last_now = 0.
        self.gripper = None
        self.expected = None

    def prepare(self, joints, points, measured):
        n = len(self.joints)
        if joints != self.joints or not isinstance(points, list) or not 2 <= len(points) <= 10000:
            raise ValueError('invalid recovery trajectory axes or size')
        if not numbers(measured, n + 1):
            raise ValueError('fresh measured entry state required')
        previous = -1.
        for p in points:
            if (set(p) != {'positions', 'velocities', 'accelerations', 'time_s'} or
                    not all(numbers(p[k], n) for k in ('positions', 'velocities', 'accelerations')) or
                    type(p['time_s']) not in (int, float) or not math.isfinite(p['time_s']) or
                    not previous < p['time_s'] <= 60):
                raise ValueError('invalid recovery trajectory point')
            for i, q in enumerate(p['positions']):
                if (not self.arm['lower'][i] <= q <= self.arm['upper'][i] or
                        abs(p['velocities'][i]) > self.arm['velocity'][i] or
                        abs(p['accelerations'][i]) > self.arm['acceleration'][i]):
                    raise ValueError('recovery trajectory exceeds arm limits')
            previous = p['time_s']
        if points[0]['time_s'] != 0 or points[-1]['time_s'] <= 0:
            raise ValueError('recovery trajectory must start at zero')
        for i in range(n):
            if (abs(points[0]['positions'][i] - measured[i]) > self.arm['start_tolerance'] or
                    abs(points[0]['velocities'][i]) > self.arm['stopped_velocity'] or
                    abs(points[-1]['velocities'][i]) > self.arm['stopped_velocity']):
                raise ValueError('trajectory must start from measured hold and finish stopped')
        # Check analytical extrema of the actual quintic interpolation, not
        # supplied derivative claims or a sampling-only approximation.
        for a, b in zip(points, points[1:]):
            dt = b['time_s'] - a['time_s']
            for i in range(n):
                poly = coefficients(a,b,i)
                if not np.isfinite(poly).all():
                    raise ValueError('nonfinite trajectory interpolation')
                velocity = np.polynomial.polynomial.polyder(poly)/dt
                acceleration = np.polynomial.polynomial.polyder(velocity)/dt
                if (any(not self.arm['lower'][i]-1e-9 <= x <= self.arm['upper'][i]+1e-9 for x in extrema(poly)) or
                        any(abs(x)>self.arm['velocity'][i]+1e-8 for x in extrema(velocity)) or
                        any(abs(x)>self.arm['acceleration'][i]+1e-8 for x in extrema(acceleration))):
                    raise ValueError('trajectory interpolation exceeds arm limits')
        return [{k: list(v) if isinstance(v, (list, tuple)) else v for k, v in p.items()} for p in points]

    def begin(self, points, measured, now, prepared=False):
        if self.status == 'running' or not math.isfinite(now) or now < 0:
            raise ValueError('recovery trajectory already active or clock invalid')
        self.points = points if prepared else self.prepare(self.joints, points, measured)
        if not numbers(measured,len(self.joints)+1) or any(abs(a-b)>self.arm['start_tolerance'] for a,b in zip(points[0]['positions'],measured)):
            raise ValueError('measured trajectory start changed during validation')
        self.curves = [[coefficients(a,b,i) for i in range(len(self.joints))] for a,b in zip(points,points[1:])]
        self.gripper = measured[-1]
        self.expected = list(measured[:-1])
        self.started = self.last_now = now
        self.deadline = now + points[-1]['time_s'] + 1.
        self.status, self.reason, self.cancel_requested = 'running', '', False

    def abort(self, reason):
        if self.status == 'running':
            self.status, self.reason = 'failed', reason

    def sample(self, now, measured, velocities, owns, healthy):
        n = len(self.joints)
        if self.status != 'running':
            return None
        if (not math.isfinite(now) or now < self.last_now or now-self.last_now > .25 or now > self.deadline or
                not owns or not healthy or not numbers(measured, n+1) or not numbers(velocities, n+1)):
            self.abort('recovery ownership, measurements, clock or deadline invalid')
            return None
        self.last_now = now
        if self.cancel_requested:
            # The host must send/verify measured hold before acknowledging cancel.
            return list(measured)
        tolerance = max(self.arm['start_tolerance'],self.arm['goal_tolerance'])
        if any(abs(q-e)>tolerance for q,e in zip(measured,self.expected)):
            self.abort('measured arm stopped tracking the validated trajectory')
            return None
        elapsed = now-self.started
        if elapsed >= self.points[-1]['time_s']:
            target = self.points[-1]['positions']
            if all(abs(a-b) <= self.arm['goal_tolerance'] for a,b in zip(target,measured)) and all(
                    abs(v) <= self.arm['stopped_velocity'] for v in velocities[:-1]):
                self.status = 'succeeded'
            self.expected = list(target)
            return list(target) + [self.gripper]
        times = [p['time_s'] for p in self.points]
        index = max(0, bisect.bisect_right(times, elapsed)-1)
        a,b = self.points[index:index+2]
        fraction = (elapsed-a['time_s'])/(b['time_s']-a['time_s'])
        self.expected = [float(np.polynomial.polynomial.polyval(fraction,c)) for c in self.curves[index]]
        return self.expected + [self.gripper]

    def cancelled_after_hold(self):
        if self.status == 'running' and self.cancel_requested:
            self.status, self.reason = 'cancelled', 'verified measured hold'
