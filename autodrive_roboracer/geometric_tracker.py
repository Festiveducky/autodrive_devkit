"""Deterministic path-tracking comparison; no optimizer or map/path recomputation."""

import math
import time
from collections import deque

import numpy as np


def rolling_recovery_reference(profile_speed, previous_command, measured_speed):
    """Keep a coast interruption from pinning a rolling recovery target at zero."""
    return min(float(profile_speed), max(float(previous_command), float(measured_speed)))


class GeometricTracker:
    """Rear-axle pure pursuit with speed-dependent lookahead and input rate limits.

    The target lies on the unchanged periodic path. Curvature is 2*y_local/distance²,
    the circle through the rear axle and target. A longer lookahead at higher speed
    reduces sensitivity to pose noise and transport delay. It can cut transitions;
    current-body, obstacle and localization supervision remain the caller's job.
    """

    def __init__(self, route, config, base_lookahead=.6, speed_lookahead=.35,
                 curvature_feedforward=False, feedforward_preview=0., yaw_feedback_gain=0.,
                 feedforward_multiplier=1., trust_speed_profile=False, curve_lookahead_angle=0.,
                 exit_lookahead_gain=0.):
        if base_lookahead <= 0 or speed_lookahead <= 0:
            raise ValueError('lookahead settings must be positive')
        self.route, self.config = route, config
        self.base_lookahead, self.speed_lookahead = base_lookahead, speed_lookahead
        self.curvature_feedforward = curvature_feedforward
        self.feedforward_preview = feedforward_preview
        if not math.isfinite(feedforward_multiplier) or not .8 <= feedforward_multiplier <= 1.2:
            raise ValueError('feedforward multiplier must be within 0.8 and 1.2')
        self.feedforward_multiplier = feedforward_multiplier
        if not math.isfinite(yaw_feedback_gain) or not 0 <= yaw_feedback_gain <= 1:
            raise ValueError('yaw feedback gain must be within zero and one')
        self.yaw_feedback_gain = yaw_feedback_gain
        self.trust_speed_profile = trust_speed_profile
        if not math.isfinite(curve_lookahead_angle) or not 0 <= curve_lookahead_angle <= 1.5:
            raise ValueError('invalid curve lookahead angle')
        self.curve_lookahead_angle = curve_lookahead_angle
        if not math.isfinite(exit_lookahead_gain) or not 0 <= exit_lookahead_gain <= 1:
            raise ValueError('exit lookahead gain must be within zero and one')
        self.exit_lookahead_gain = exit_lookahead_gain
        self.speed_samples = deque(maxlen=3)
        self.ready, self.busy, self.error = True, False, None
        self.result, self.progress, self.generation = None, None, None

    def submit(self, state, previous, references, generation, queued_controls=None,
               measured_yaw_rate=None, steering_dt=None):
        started = time.monotonic()
        c = self.config
        if generation != self.generation:
            self.progress = None
            self.speed_samples.clear()
            self.generation = generation
        x = np.asarray(state, dtype=float)
        prior = np.asarray(previous, dtype=float)
        steering_period = c.control_period if steering_dt is None else float(steering_dt)
        if (x.shape != (7,) or prior.shape != (2,)
                or not np.isfinite(x).all() or not np.isfinite(prior).all()
                or not math.isfinite(steering_period)
                or not 0 <= steering_period <= c.sensor_timeout):
            self.result = dict(valid=False, status='invalid geometric tracker state',
                               generation=generation, sent=started, solve_s=0.)
            return
        rear = x[:2]-c.lr*np.array([math.cos(x[2]), math.sin(x[2])])
        # Reject an isolated velocity spike in steering geometry/yaw feedback.
        # Keep the actual measured speed for longitudinal control and supervision.
        self.speed_samples.append(max(0., float(x[3])))
        steering_speed = float(np.median(self.speed_samples))
        self.progress, _, _ = self.route.project(rear, x[2], self.progress)
        progress, yaw = self.progress, x[2]
        lookahead = self.base_lookahead+self.speed_lookahead*steering_speed
        nominal_lookahead = lookahead
        exit_fraction = 0.
        if self.exit_lookahead_gain:
            # Extend error-feedback preview only as a bend unwinds toward a
            # faster exit. Inspect the entire extended window so another bend
            # or an S transition cannot be mistaken for an open straight.
            phase = progress+np.linspace(0., lookahead*(1+self.exit_lookahead_gain), 13)
            _, _, bends, speeds = self.route.at(phase)
            bend = abs(float(bends[0]))
            signed = np.asarray(bends)*np.sign(bends[0])
            if (bend > .15 and min(signed) >= -.05
                    and max(abs(bends)) <= 1.15*bend
                    and speeds[-1] > speeds[0]+.2):
                exit_fraction = float(np.clip(1-abs(bends[-1])/bend, 0., 1.))
                lookahead *= 1+self.exit_lookahead_gain*exit_fraction
        if self.curve_lookahead_angle:
            _, _, current_k, _ = self.route.at(progress)
            _, _, future_k, _ = self.route.at(progress+steering_speed*self.feedforward_preview)
            bend = max(abs(current_k), abs(future_k))
            lookahead = min(lookahead, max(.45, self.curve_lookahead_angle/max(bend, 1e-6)))
        target, _, _, _ = self.route.at(progress+lookahead)
        difference = target-rear
        lateral = -math.sin(yaw)*difference[0]+math.cos(yaw)*difference[1]
        curvature = 2*lateral/max(float(difference@difference), .01)
        feedforward_curvature = 0.
        feedback_curvature = curvature
        if self.curvature_feedforward:
            point, heading, path_curvature, _ = self.route.at(progress)
            nominal = target-point
            nominal_lateral = -math.sin(heading)*nominal[0]+math.cos(heading)*nominal[1]
            nominal_pursuit = 2*nominal_lateral/max(float(nominal@nominal), .01)
            # Preserve PP's error feedback while removing its changing-curvature
            # chord bias. On the path, this requests the path's actual curvature.
            if self.feedforward_preview:
                _, _, path_curvature, _ = self.route.at(
                    progress+steering_speed*self.feedforward_preview)
            feedback_curvature = curvature-nominal_pursuit
            feedforward_curvature = self.feedforward_multiplier*float(path_curvature)
            curvature = feedback_curvature+feedforward_curvature
        requested_delta = math.atan((c.lf+c.lr)*curvature)
        geometric_delta = requested_delta
        yaw_correction = 0.
        if (measured_yaw_rate is not None and math.isfinite(measured_yaw_rate)
                and steering_speed > 1. and self.yaw_feedback_gain):
            # Close the loop on the achieved turn, rather than assuming wheel
            # angle equals curvature at speed. No integral can wind up at grip
            # saturation. The existing physical angle/rate limits still apply.
            achieved_delta = math.atan((c.lf+c.lr)*measured_yaw_rate/steering_speed)
            yaw_correction = self.yaw_feedback_gain*(geometric_delta-achieved_delta)
            requested_delta += yaw_correction
        angle_delta = float(np.clip(requested_delta, -c.steering_limit, c.steering_limit))
        delta = float(np.clip(angle_delta, prior[1]-c.steering_rate*steering_period,
                              prior[1]+c.steering_rate*steering_period))
        desired = float(references[0, 3])
        # A brief supervisor coast is a zero-throttle request, not a physical
        # velocity reset. Resume from measured rolling speed rather than ramping
        # a virtual setpoint up from zero while an already-moving car coasts to rest.
        speed_base = x[3] if prior[0] < .03 and x[3] > .1 else prior[0]
        if not self.trust_speed_profile:
            desired = float(np.clip(desired, max(0., speed_base-c.coast_deceleration*c.control_period),
                                    min(c.maximum_speed, speed_base+c.acceleration*c.control_period)))
        desired = min(desired, float(references[0, 3]), c.maximum_speed)
        elapsed = time.monotonic()-started
        self.result = dict(valid=True, status='pure pursuit comparison', generation=generation,
                           sent=started, solve_s=elapsed, command=[desired, delta],
                           steering_requested_rad=requested_delta,
                           steering_slew_interval_s=steering_period,
                           geometric_steering_rad=geometric_delta,
                           yaw_steering_correction_rad=yaw_correction,
                           measured_yaw_rate_rad_s=measured_yaw_rate,
                           steering_speed_m_s=steering_speed,
                           feedforward_multiplier=self.feedforward_multiplier,
                           feedforward_curvature_1_m=feedforward_curvature,
                           feedback_curvature_1_m=feedback_curvature,
                           steering_angle_limit_active=abs(angle_delta-requested_delta) > 1e-8,
                           steering_rate_limit_active=abs(delta-angle_delta) > 1e-8,
                           lookahead_m=lookahead, nominal_lookahead_m=nominal_lookahead,
                           exit_lookahead_fraction=exit_fraction, target_xy=target.tolist())

    def poll(self):
        result, self.result = self.result, None
        return result

    def close(self):
        self.result = None
