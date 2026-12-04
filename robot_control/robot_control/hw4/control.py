"""HW2/HW3-style pulse, settle, observe control for the HW4 roadmaps."""

from concurrent.futures import ThreadPoolExecutor
from copy import deepcopy
from dataclasses import asdict, replace
import math
from threading import Event
from typing import NamedTuple

import numpy as np

from robot_control.hw4.course import EPS
from robot_control.hw4.localization import FixedMapLocalizer
from robot_control.hw4.planning import plan_course
from robot_control.slam.observations import planar_observation, tag_id_from_frame
from robot_control.slam.trajectory import action_to_goal

PERIOD = 0.05
WATCHDOG = 0.15
STOP = (0.0, 0.0)


class TagObservation(NamedTuple):
    tag: int
    source_stamp_s: float
    captured_at: float
    measurement: tuple[float, float]
    result: str


# Values copied explicitly from the prior HW4 runtime. HW3 behavior is unchanged.
DEFAULTS = dict(
    camera_frame='camera_frame', camera_forward_m=0.0889, camera_left_m=0.0, camera_yaw_rad=0.0,
    forward_left=0.25, forward_right=0.20, forward_speed_mps=0.219070,
    left_left=-0.45, left_right=0.30, left_rate_rps=2.117690,
    right_left=0.45, right_right=-0.30, right_rate_rps=1.969739,
    settle_s=0.35, observe_s=0.25, max_observation_age_s=0.6, max_tag_range_m=4.0,
    translation_noise=0.08, rotation_noise=0.15, innovation_gate=9.21,
    measurement_noise_m=0.08, range_noise_fraction=0.04,
    max_position_std_m=0.60, max_heading_std_rad=0.80, heading_tolerance_rad=0.10,
    startup_timeout_s=30.0, route_timeout_s=600.0,
    planning_timeout_s=15.0, max_tag_incidence_deg=75.0,
    min_pulse_s=0.05, max_pulse_s=0.15,
    log_directory='~/.ros/hw4',
)


def validate_settings(cfg):
    for key, default in DEFAULTS.items():
        value = cfg[key]
        if isinstance(default, str):
            if not isinstance(value, str) or not value:
                raise ValueError(f'{key} must be nonempty text')
            continue
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError(f'{key} must be finite numeric data')
        if key.startswith('camera_'):
            continue
        if key.endswith(('_left', '_right')):
            if abs(value) > 0.5:
                raise ValueError(f'{key} exceeds the motor command bound')
        elif value <= 0:
            raise ValueError(f'{key} must be positive')
    if not 0 < cfg['max_tag_incidence_deg'] < 90:
        raise ValueError('max_tag_incidence_deg must be between 0 and 90 degrees')
    if cfg['settle_s'] < WATCHDOG:
        raise ValueError('Settling must include the motor watchdog interval')
    if not PERIOD <= cfg['min_pulse_s'] <= cfg['max_pulse_s'] <= WATCHDOG:
        raise ValueError('Pulse durations must be between one command tick and the watchdog')
    # The watchdog limits the gap between commands during a pulse.
    forward_pulse_s = cfg.get('max_forward_pulse_s', cfg['max_pulse_s'])
    if (isinstance(forward_pulse_s, bool) or not isinstance(forward_pulse_s, (int, float))
            or not math.isfinite(forward_pulse_s) or forward_pulse_s < cfg['min_pulse_s']):
        raise ValueError('max_forward_pulse_s must be finite and at least min_pulse_s')
    for duration in (cfg['min_pulse_s'], cfg['max_pulse_s'], forward_pulse_s):
        ticks = duration / PERIOD
        if not math.isfinite(ticks) or abs(ticks - round(ticks)) > EPS:
            raise ValueError('Pulse durations must be whole command ticks')


def valid_estimate(localizer):
    covariance = localizer.P[:3, :3]
    return (np.isfinite(localizer.x).all() and np.isfinite(localizer.P).all()
            and np.allclose(covariance, covariance.T, atol=1e-10)
            and np.linalg.eigvalsh(covariance)[0] >= -1e-10)


def tag_incidence(translation, rotation):
    """Angle between tag-face normal and camera sightline (0 = front-on).

    Only the viewing geometry decides usability, never the tag ID. A grazing
    detection is skipped so other tags and commanded-motion prediction continue.
    """
    vector = np.array([translation.x, translation.y, translation.z], dtype=float)
    quaternion = np.array([rotation.x, rotation.y, rotation.z, rotation.w], dtype=float)
    if not np.isfinite(vector).all() or not np.isfinite(quaternion).all():
        raise ValueError('Nonfinite tag pose')
    distance, norm = np.linalg.norm(vector), np.linalg.norm(quaternion)
    if distance <= 0 or norm < 1e-6:
        raise ValueError('Invalid tag pose')
    x, y, z, w = quaternion / norm
    normal = np.array([2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y)])
    cosine = min(1.0, abs(float(normal @ vector)) / distance)
    return math.degrees(math.acos(cosine))


def observe_stopped_tag(tf, now, ros_now, stopped_at, stamps, landmarks, localizer, c, record):
    """Process a settled tag and return its measurement and update result."""
    tag = tag_id_from_frame(tf.child_frame_id)
    stamp = tf.header.stamp.sec + tf.header.stamp.nanosec * 1e-9
    age = ros_now - stamp
    reason = None
    if tag not in landmarks:
        reason = 'unknown_tag'
    elif tf.header.frame_id != c['camera_frame']:
        reason = 'wrong_frame'
    # Floating conversion of sec/nanosec can differ by a fraction of a
    # microsecond at Unix epochs; this is not a future-frame allowance.
    elif not math.isfinite(age) or not -1e-6 <= age <= c['max_observation_age_s']:
        reason = 'stale_or_future'
    elif now - age < stopped_at + c['settle_s']:
        reason = 'before_settling'
    elif stamp <= stamps.get(tag, -math.inf):
        reason = 'duplicate_or_out_of_order'
    if reason:
        record('observation_rejected', tag=tag, reason=reason)
        return
    stamps[tag] = stamp
    translation = tf.transform.translation
    try:
        incidence = tag_incidence(translation, tf.transform.rotation)
        if incidence > c['max_tag_incidence_deg']:
            record('observation_rejected', tag=tag, reason='grazing_view',
                        incidence_deg=incidence, source_stamp_s=stamp)
            return
        forward, left = planar_observation(translation.x, translation.y, translation.z,
                                           c['camera_forward_m'], c['camera_left_m'], c['camera_yaw_rad'])
        if not 0.1 <= math.hypot(forward, left) <= c['max_tag_range_m']:
            raise ValueError('out of range')
    except ValueError:
        record('observation_rejected', tag=tag, reason='invalid_pose_or_range')
        return
    noise = c['measurement_noise_m'] + c['range_noise_fraction'] * math.hypot(forward, left)
    result = localizer.observe(tag, forward, left, noise)
    record('observation', tag=tag, result=result, source_stamp_s=stamp, incidence_deg=incidence,
           pose=localizer.x[:3].tolist(), covariance=localizer.P[:3, :3].tolist(),
           diagnostics=localizer.last_diagnostics)
    return TagObservation(tag, stamp, now - max(0.0, age), (forward, left), result)


class NavigationCore:
    """Follow ordered waypoints using a surveyed map, poses, and timed wheel pulses."""

    def __init__(self, course, objective='safety', drive=False, settings=None,
                 now=0.0, record=None, executor=None, waypoint_path=None):
        self.course = course
        self.objective = objective
        if objective not in ('safety', 'distance'):
            raise ValueError('objective must be safety or distance')
        self.drive = drive
        self.cfg = dict(DEFAULTS, **(settings or {}))
        validate_settings(self.cfg)
        c = self.cfg
        self.localizer = FixedMapLocalizer(course, c['translation_noise'], c['rotation_noise'],
                                           c['innovation_gate'],
                                           max_position_correction_m=c.get('max_position_correction_m'))
        self.record = record or (lambda event, **fields: None)
        self.fixed_path = None if waypoint_path is None else tuple(waypoint_path)
        if self.fixed_path is not None:
            if (len(self.fixed_path) < 2 or self.fixed_path[0] != course.start
                    or not all(course.feasible(a, b) for a, b in zip(self.fixed_path, self.fixed_path[1:]))):
                raise ValueError('Waypoint path must start at the surveyed pose and stay in reserved free space')
        elif course.goal is None:
            raise ValueError('Roadmap navigation requires a goal')
        self.executor = executor
        if self.fixed_path is None and self.executor is None:
            self.executor = ThreadPoolExecutor(max_workers=1, thread_name_prefix='hw4-plan')
        self.start = self.previous = self.stopped_at = now
        self.next_decision = now + c['settle_s'] + c['observe_s']
        self.motion = self.wheels = STOP
        self.finished = False
        self.outcome = None
        self.last_tag = self.run_started = None
        self.plan = self.future = None
        self.generation = 0
        self.pulse_ticks_left = 0
        self.target = 1
        self.stamps = {}
        self.cancel = Event()
        self.record('start_anchor', pose=self.localizer.x[:3].tolist(),
                    covariance=self.localizer.P[:3, :3].tolist(),
                    release='first translational prediction; alignment pivots retain x/y')
        if self.fixed_path is None:
            self.request_plan(now, 'startup')

    @property
    def points(self):
        if self.fixed_path is not None:
            return self.fixed_path
        return None if self.plan is None else self.plan.points

    def stop(self, now):
        self.motion = self.wheels = STOP
        self.pulse_ticks_left = 0
        self.stopped_at = now
        self.next_decision = now + self.cfg['settle_s'] + self.cfg['observe_s']

    def fault(self, now, reason):
        if self.finished:
            return
        self.stop(now)
        self.cancel.set()
        self.finished = True
        self.outcome = 'fault'
        self.record('fault', reason=reason, pose=self.localizer.x[:3].tolist(),
                    generation=self.generation,
                    run_s=None if self.run_started is None else now - self.run_started)

    def request_plan(self, now, reason):
        if self.future is not None or self.finished:
            return
        if self.fixed_path is not None:
            self.fault(now, reason)
            return
        self.stop(now)
        self.plan = None
        self.generation += 1
        try:
            snapshot = replace(self.course, start=tuple(self.localizer.x[:2]),
                               landmarks=dict(self.course.landmarks))
        except ValueError as error:
            self.fault(now, f'Corrected start cannot be planned safely: {error}')
            return
        self.cancel = Event()
        self.planning_at = now
        self.record('planning', generation=self.generation, reason=reason, start_m=snapshot.start)
        self.future = self.executor.submit(plan_course, deepcopy(snapshot), self.objective,
                                           self.cfg['planning_timeout_s'], self.cancel)

    def poll_plan(self, now):
        if self.future is None or self.finished:
            return
        if now - self.planning_at > self.cfg['planning_timeout_s']:
            self.fault(now, 'Planning deadline exceeded')
            return
        if not self.future.done():
            return
        future, self.future = self.future, None
        try:
            plan = future.result()
        except Exception as error:
            self.fault(now, f'Planning failed: {error}')
            return
        self.plan = plan
        self.target = min(1, len(plan.points) - 1)
        self.record('plan', generation=self.generation, objective=self.objective, **asdict(plan))

    def observe_tf(self, tf, now, ros_now):
        if self.motion != STOP or self.finished:
            return
        observation = observe_stopped_tag(
            tf, now, ros_now, self.stopped_at, self.stamps, self.course.landmarks,
            self.localizer, self.cfg, self.record,
        )
        if observation is None:
            return
        if observation.result == 'updated':
            self.last_tag = observation.captured_at
        elif observation.result == 'position_jump' and self.drive:
            correction = self.localizer.last_diagnostics['position_correction_m']
            self.fault(now, f'AprilTag update would move the position estimate by {correction:.2f} m')
        return observation

    def step(self, now, bridge_ready=True, publishers=1):
        """Return wheels every command tick, including zeros after a latched stop."""
        dt, self.previous = now - self.previous, now
        if self.finished:
            return STOP
        if not valid_estimate(self.localizer):
            self.fault(now, 'Invalid pose or covariance')
            return STOP
        if not math.isfinite(dt) or dt < 0 or (self.motion != STOP and dt >= WATCHDOG - EPS):
            self.fault(now, 'Control timing gap while moving or monotonic clock reversal')
            return STOP
        if self.motion != STOP:
            was_anchored = self.localizer.position_anchored
            self.localizer.predict(*self.motion, dt)
            if not valid_estimate(self.localizer):
                self.fault(now, 'Invalid prediction')
                return STOP
            if was_anchored and not self.localizer.position_anchored:
                self.record('start_anchor_released', generation=self.generation,
                            pose=self.localizer.x[:3].tolist(),
                            covariance=self.localizer.P[:3, :3].tolist())
            self.record('prediction', dt_s=dt, motion=self.motion, pose=self.localizer.x[:3].tolist())
            # Count delivered command ticks, rather than comparing a deadline
            # with a slightly early timer callback and adding an entire extra tick.
            self.pulse_ticks_left -= 1
            if self.pulse_ticks_left <= 0:
                self.end_pulse(now)
        self.poll_plan(now)
        if not self.drive or self.finished:
            return STOP
        c = self.cfg
        if publishers > 1:
            self.fault(now, 'Another motor_commands publisher is active')
        elif self.run_started is None:
            if now - self.start > c['startup_timeout_s']:
                reason = ('Startup timeout waiting for the motor bridge' if self.fixed_path is not None
                          else 'Startup timeout waiting for plan, mapped tag or motor bridge')
                self.fault(now, reason)
            elif (bridge_ready and self.points is not None
                  and (self.fixed_path is not None or self.last_tag is not None)
                  and now >= self.next_decision):
                self.run_started = now
                self.record('run_start', generation=self.generation)
        elif now - self.run_started > c['route_timeout_s']:
            self.fault(now, 'Route timeout')
        elif not bridge_ready:
            self.fault(now, 'Motor bridge subscriber disappeared')
        elif (max(self.localizer.P[0, 0], self.localizer.P[1, 1]) > c['max_position_std_m'] ** 2
              or self.localizer.P[2, 2] > c['max_heading_std_rad'] ** 2):
            self.fault(now, 'Pose uncertainty exceeded its global limit')
        elif self.motion == STOP and self.points is not None and now >= self.next_decision:
            self.decide(now)
        return self.wheels

    def waypoint_action(self, waypoint):
        return action_to_goal(self.localizer.x[:3], waypoint,
                              self.course.waypoint_tolerance, self.cfg['heading_tolerance_rad'])

    def pulse_ticks(self, action, error, speed):
        c = self.cfg
        maximum_pulse_s = c['max_pulse_s']
        if action == 'forward':
            maximum_pulse_s = c.get('max_forward_pulse_s', maximum_pulse_s)
        minimum_ticks = round(c['min_pulse_s'] / PERIOD)
        maximum_ticks = round(maximum_pulse_s / PERIOD)
        return max(minimum_ticks, min(maximum_ticks, round(error / (speed * PERIOD))))

    def decide(self, now):
        c = self.cfg
        point = tuple(self.localizer.x[:2])
        # Keep only the known-map body/margin checks. Small pose corrections
        # steer the next pulse; there is no tracking-error or covariance tube stop.
        minimum = self.course.robot_radius + self.course.margin
        if self.course.clearance(point, point) <= minimum:
            self.fault(now, 'Estimated robot footprint intersects the obstacle/wall margin')
            return
        points = self.points
        waypoint = points[self.target]
        action, error = self.waypoint_action(waypoint)
        if action == 'arrived':
            self.arrive(now, points, point, minimum)
            return
        if self.course.clearance(point, waypoint) <= minimum:
            self.request_plan(now, 'Corrected waypoint connector crosses an obstacle')
            return
        speed = c['forward_speed_mps'] if action == 'forward' else c[f'{action}_rate_rps']
        ticks = self.pulse_ticks(action, error, speed)
        if action == 'forward':
            theta = self.localizer.x[2]
            minimum_ticks = round(c['min_pulse_s'] / PERIOD)
            for ticks in range(ticks, minimum_ticks - 1, -1):
                reach = speed * (ticks * PERIOD + WATCHDOG)
                end = (point[0] + reach * math.cos(theta), point[1] + reach * math.sin(theta))
                if self.course.clearance(point, end) > minimum:
                    break
            else:
                self.fault(now, 'Forward pulse would cross an obstacle/wall margin')
                return
        self.motion = (speed, 0.0) if action == 'forward' else (0.0, speed if action == 'left' else -speed)
        self.wheels = (c[f'{action}_left'], c[f'{action}_right'])
        self.pulse_ticks_left = ticks
        self.record('pulse', action=action, ticks=ticks, duration_s=ticks * PERIOD,
                    waypoint=self.target, wheels=self.wheels, generation=self.generation)

    def arrive(self, now, points, point, minimum):
        if self.target == len(points) - 1:
            self.finished = True
            self.outcome = 'complete'
            self.motion = self.wheels = STOP
            self.record('complete', run_s=now - self.run_started,
                        generation=self.generation, pose=self.localizer.x[:3].tolist())
        elif self.course.clearance(point, points[self.target + 1]) <= minimum:
            self.request_plan(now, 'Next waypoint connector crosses an obstacle')
        else:
            self.record('waypoint', target=self.target, generation=self.generation)
            self.target += 1

    def end_pulse(self, now):
        self.stop(now)

    def close(self):
        self.cancel.set()
        if self.future is not None:
            self.future.cancel()
        if self.executor is not None:
            self.executor.shutdown(wait=False, cancel_futures=True)
