"""Track-independent gates for the mapping-to-racing session."""

import math

import numpy as np

from autodrive_roboracer.track_geometry import footprint_offsets, footprint_world


def coasting_handoff(grid, pose, speed, steering, vehicle, deceleration=.25, latency=.35):
    """Check the complete predicted zero-throttle stop, including steering expiry.

    The mapping controller holds steering for at most three seconds after disable.
    This is a conservative constant-deceleration prior, not identified braking.
    Unknown cells and the existing complete planning footprint remain blocked.
    """
    if (grid is None or np.shape(pose) != (3,)
            or not np.isfinite([*pose, speed, steering, deceleration, latency]).all()
            or speed < 0 or deceleration <= 0 or latency < 0 or abs(steering) > 1.):
        return dict(valid=False, reason='invalid coasting inputs')
    distance = speed*latency+speed**2/(2*deceleration)
    hold_time = min(3., speed/deceleration)
    held_distance = speed*latency+speed*hold_time-.5*deceleration*hold_time**2
    s = np.linspace(0., distance, max(1, math.ceil(distance/vehicle.validation_spacing)+1))
    arc = np.minimum(s, held_distance)
    curvature = math.tan(steering*vehicle.max_steering_angle)/vehicle.wheelbase
    if abs(curvature) < 1e-8:
        local = np.column_stack((s, np.zeros_like(s)))
    else:
        angle = curvature*arc
        local = np.column_stack((np.sin(angle)/curvature+(s-arc)*np.cos(angle),
                                 (1-np.cos(angle))/curvature+(s-arc)*np.sin(angle)))
    co, si = math.cos(pose[2]), math.sin(pose[2])
    points = local@np.array([[co, si], [-si, co]])+pose[:2]
    heading = pose[2]+curvature*arc
    body = footprint_world(points, heading, footprint_offsets(vehicle, dense=True))
    minimum = float(grid.clearance(body).min())
    return dict(valid=minimum >= vehicle.clearance_required,
                reason='clear' if minimum >= vehicle.clearance_required else 'coasting footprint',
                minimum_clearance_m=minimum, required_clearance_m=vehicle.clearance_required,
                stopping_distance_m=distance)


def planning_stop_status(speed, control, velocity_fresh, control_fresh):
    """Authorize stationary offline work, not subsequent vehicle motion.

    Route validation and tracker arming enforce clearance separately. A stopped
    exploration pose need not already satisfy the reference line's margins.
    """
    if not velocity_fresh or not math.isfinite(speed):
        return dict(valid=False, reason='waiting for fresh measured velocity')
    if abs(speed) >= .1:
        return dict(valid=False, reason='waiting for car to stop')
    if not control_fresh or control is None:
        return dict(valid=False, reason='waiting for fresh mapping command')
    throttle = control.get('throttle')
    if throttle is None or not math.isfinite(throttle) or abs(throttle) > 1e-6:
        return dict(valid=False, reason='waiting for zero throttle')
    return dict(valid=True, reason='stationary with zero throttle')


class MappingLapCounter:
    """First fresh relative crossing; simulator coordinates never enter planning."""

    def __init__(self, packet):
        self.epoch = packet['epoch']
        self.count = int(packet['lap_count'])
        self.stamp = float(packet['stamp_s'])
        self.complete = False

    def observe(self, packet, distance):
        if self.complete:
            return True
        if packet is None or float(packet['stamp_s']) <= self.stamp:
            return False
        self.stamp = float(packet['stamp_s'])
        count = int(packet['lap_count'])
        if packet['epoch'] != self.epoch or count < self.count:
            raise RuntimeError('simulator reset during mapping; restart from the track start')
        if count > self.count:
            self.count = count
            # Ignore a start-line crossing before leaving the starting region.
            self.complete = distance > 6.
        return self.complete


class LoopClosure:
    """Require departure, travel, return position and heading, not a timer or track ID."""

    def __init__(self):
        self.points = []
        self.distance = 0.
        self.departed = False
        self.map_corrections = 0
        self.anchors = []

    def observe(self, pose):
        if len(pose) != 3 or not all(math.isfinite(v) for v in pose):
            return False
        if self.points:
            step = math.dist(pose[:2], self.points[-1][:2])
            if step > .5:  # A pose jump cannot count as travel or loop closure.
                self.map_corrections += 1
                self.points.append(tuple(pose))
                return False
            if step < .02:
                return False
            self.distance += step
        self.points.append(tuple(pose))
        if self.distance <= 2.:
            self.anchors.append(tuple(pose))
        origin = self.points[0]
        radius = math.dist(pose[:2], origin[:2])
        self.departed |= radius > 2.

        def close(anchor):
            heading = math.atan2(math.sin(pose[2]-anchor[2]), math.cos(pose[2]-anchor[2]))
            return math.dist(pose[:2], anchor[:2]) < .75 and abs(heading) < .4
        return self.departed and self.distance > 6. and any(close(a) for a in self.anchors)

    @property
    def clockwise(self):
        pairs = zip(self.points, self.points[1:]+self.points[:1])
        area = sum(a[0]*b[1]-b[0]*a[1] for a, b in pairs)
        if abs(area) < 1.:
            raise ValueError('mapped traversal does not enclose a usable loop')
        return area < 0


class PathAcquisition:
    """Require sustained measured alignment before releasing the starting pace."""

    def __init__(self):
        self.since = self.last = None

    def observe(self, status):
        if (status.get('fault') or not status.get('enabled') or not status.get('input_ready')
                or status.get('localization_recovery', True)):
            self.since = self.last = None
            return False
        if (status.get('heartbeat')
                or status.get('reason') == 'waiting for fresh physical control step'):
            return False
        stamp = status.get('stamp_s')
        heading = status.get('heading_error_rad')
        error = status.get('tracking_error_m')
        if any(x is None or not math.isfinite(x) for x in (stamp, heading, error)):
            self.since = self.last = None
            return False
        if self.last is not None and stamp <= self.last:
            return False
        if self.last is not None and stamp-self.last > .3:
            self.since = None
        self.last = stamp
        if status.get('healthy') and error < .1 and abs(heading) < .12:
            if self.since is None:
                self.since = stamp
            return stamp-self.since >= .75
        self.since = None
        return False


class InitialPathCapture:
    """Use the full envelope immediately if aligned; otherwise capture gently once."""

    def __init__(self, error, heading):
        if not all(math.isfinite(v) for v in (error, heading)):
            raise ValueError('initial path alignment must be finite')
        self.active = error >= .1 or abs(heading) >= .12
        self.gate = PathAcquisition()

    def limit(self, stamp, error, heading, healthy=True):
        if self.active and self.gate.observe(dict(
                stamp_s=stamp, tracking_error_m=error, heading_error_rad=heading,
                enabled=True, input_ready=healthy, healthy=healthy,
                localization_recovery=not healthy)):
            self.active = False
        return .5 if self.active else math.inf


class PaceProgress:
    """Increase only after two full clean route lengths, independent of lap telemetry."""

    def __init__(self, initial=2., maximum=5.5):
        if not 0 < initial <= maximum:
            raise ValueError('initial pace must be positive and no greater than maximum')
        self.pace, self.maximum = initial, maximum
        self.origin = None
        self.laps = self.clean = 0
        self.lap_clean = True
        self.last_stamp = None

    def limit_to_profile(self, peak):
        if not math.isfinite(peak) or peak <= 0:
            raise ValueError('profile peak must be positive and finite')
        self.maximum = max(self.pace, min(self.maximum, peak))

    @property
    def maximum_validated(self):
        return self.pace >= self.maximum-1e-8 and self.clean >= 2

    def observe(self, status):
        # A command-lease refresh is not a failed physical control update.
        # Real recovery/fault reports still invalidate the lap.
        if ((status.get('heartbeat')
             or status.get('reason') == 'waiting for fresh physical control step')
                and status.get('input_ready') and not status.get('fault')
                and not status.get('localization_recovery', True)):
            return None
        stamp = status.get('stamp_s')
        if stamp is not None:
            if self.last_stamp is not None and stamp <= self.last_stamp:
                return None
            self.last_stamp = stamp
        progress, length = status.get('progress_m'), status.get('route_length_m')
        if progress is None or not length or length <= 0:
            return None
        if self.origin is None:
            self.origin = progress
        self.lap_clean &= (status.get('healthy', False)
                           and not status.get('localization_recovery', True)
                           and status.get('tracking_error_m', math.inf) < .15
                           and status.get('pose_uncertainty_radius_m', math.inf) < .1)
        completed = int(max(0., progress-self.origin)/length)
        if completed <= self.laps:
            return None
        # A missing entire lap of status cannot earn a pace increase.
        self.clean = self.clean+1 if self.lap_clean and completed == self.laps+1 else 0
        self.laps = completed
        self.lap_clean = True
        if self.clean >= 2 and self.pace < self.maximum:
            return min(self.maximum, self.pace+.5)
        return None

    def accepted(self, pace):
        if not self.pace < pace <= min(self.maximum, self.pace+.500001):
            raise ValueError('invalid rolling pace increase')
        self.pace, self.clean = pace, 0
