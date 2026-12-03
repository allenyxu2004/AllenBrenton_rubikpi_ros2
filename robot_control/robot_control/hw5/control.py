"""Pulse controller with a localized virtual perimeter and explicit lane progress."""

import math

import numpy as np

from robot_control.hw4.control import (
    DEFAULTS as HW4_DEFAULTS, PERIOD, STOP, WATCHDOG, observe_stopped_tag,
    valid_estimate, validate_settings,
)
from robot_control.hw4.course import EPS, point_segment_distance
from robot_control.hw4.localization import FixedMapLocalizer
from robot_control.slam.trajectory import action_to_goal

DEFAULTS = dict(HW4_DEFAULTS, log_directory='~/.ros/hw5', route_timeout_s=1800.0,
                max_position_std_m=.12, max_heading_std_rad=.30)
del DEFAULTS['planning_timeout_s']
DEFAULTS.update(max_tag_gap_s=8.0, uncertainty_sigma=2.0, max_scan_pulses=24,
                max_lane_retries=2, max_cross_track_m=.10, reentry_overlap_m=.10)


def validate_controller(settings):
    validate_settings(dict(HW4_DEFAULTS, **settings))
    for key in ('max_tag_gap_s', 'uncertainty_sigma', 'max_cross_track_m', 'reentry_overlap_m'):
        if type(settings[key]) not in (int, float) or not math.isfinite(settings[key]) or settings[key] <= 0:
            raise ValueError(f'{key} must be finite and positive')
    for key in ('max_scan_pulses', 'max_lane_retries'):
        if type(settings[key]) is not int or settings[key] < 1:
            raise ValueError(f'{key} must be a positive integer')


class CoverageCore:
    def __init__(self, course, drive=False, settings=None, now=0., record=None):
        if drive and not course.surveyed:
            raise ValueError('Drive requires a measured course and footprint (surveyed: true)')
        self.course = course
        self.lanes = course.lanes
        self.drive = drive
        self.cfg = dict(DEFAULTS, **(settings or {}))
        validate_controller(self.cfg)
        c = self.cfg
        self.localizer = FixedMapLocalizer(course.geometry, c['translation_noise'],
                                           c['rotation_noise'], c['innovation_gate'])
        self.record = record or (lambda event, **fields: None)
        self.started = self.previous = self.stopped_at = now
        self.next_decision = now + c['settle_s'] + c['observe_s']
        self.run_started = self.last_tag = self.outcome = None
        self.stamps = {}
        self.lane = self.retries = self.scan_pulses = self.ticks_left = 0
        self.phase = 'approach'
        self.scan_active = False
        self.scan_origin = self.reentry = None
        self.refresh_at = self.refresh_point = None
        self.wheels = self.motion = STOP
        self.pulse_start = None
        self.pulse_deadline = now

    @property
    def pose(self):
        return self.localizer.x[:3].tolist()

    def observe_tf(self, tf, now, ros_now):
        if self.motion != STOP or self.outcome is not None:
            return
        accepted = observe_stopped_tag(tf, now, ros_now, self.stopped_at, self.stamps,
                                       self.course.geometry.landmarks, self.localizer, self.cfg, self.record)
        if accepted is not None:
            self.last_tag = accepted

    def stop(self, now):
        self.wheels = self.motion = STOP
        self.ticks_left = 0
        self.stopped_at = now
        self.next_decision = now + self.cfg['settle_s'] + self.cfg['observe_s']

    def finish(self, now, outcome, reason):
        if self.outcome is not None:
            return
        self.stop(now)
        self.outcome = outcome
        self.record(outcome, reason=reason, completed_lanes=self.lane,
                    run_s=None if self.run_started is None else now - self.run_started)

    def pulse_clearance(self, action, ticks):
        """Residual clearance over the proposed pulse plus watchdog motion."""
        c, course = self.cfg, self.course
        x, y, heading = self.pose
        pose_covariance = self.localizer.P[:3, :3]
        sigma_xy = math.sqrt(max(0., np.linalg.eigvalsh(pose_covariance[:2, :2])[-1]))
        sigma_yaw = math.sqrt(max(0., pose_covariance[2, 2]))
        uncertainty = max(course.position_error, c['uncertainty_sigma'] * sigma_xy)
        allowance = course.footprint.enclosing_radius + course.wall_margin + uncertainty
        if action == 'forward':
            # The serial bridge evaluates its watchdog at the 20 Hz transmit tick.
            reach = (c['forward_speed_mps'] * course.speed_factor * (ticks * PERIOD + WATCHDOG + PERIOD)
                     + course.coast)
            error = min(math.pi, max(course.heading_error, c['uncertainty_sigma'] * sigma_yaw))
            left, bottom, right, top = course.geometry.bounds
            faces = ((x - left, math.pi), (right - x, 0.),
                     (y - bottom, -math.pi / 2), (top - y, math.pi / 2))
            return min(distance - allowance - reach * max(0., math.cos(
                max(0., abs(math.remainder(heading - normal, math.tau)) - error)))
                for distance, normal in faces)
        allowance += course.pivot_drift * (1 + self.scan_pulses)
        return course.geometry.clearance((x, y), (x, y)) - allowance

    def command(self, action, error, now, scan=False):
        c = self.cfg
        speed = c['forward_speed_mps'] if action == 'forward' else c[f'{action}_rate_rps']
        low = round(c['min_pulse_s'] / PERIOD)
        high = round(c['max_pulse_s'] / PERIOD)
        requested = max(low, min(high, round(error / (speed * PERIOD))))
        for ticks in range(requested, low - 1, -1):
            clearance = self.pulse_clearance(action, ticks)
            if clearance > EPS:
                break
            if action != 'forward':
                return False  # Calibrated pivot drift covers the entire permitted pulse length.
        else:
            return False
        self.pulse_start = self.pose
        self.motion = (speed, 0.) if action == 'forward' else (0., speed if action == 'left' else -speed)
        self.wheels = (c[f'{action}_left'], c[f'{action}_right'])
        self.ticks_left = ticks
        self.pulse_deadline = now + ticks * PERIOD
        self.record('pulse', action=action, scan=scan, lane=self.lane, phase=self.phase,
                    wheels=self.wheels, ticks=ticks, residual_clearance_m=float(clearance))
        return True

    def retry_lane(self, now, reason, inward=False):
        if self.retries >= self.cfg['max_lane_retries'] or self.phase == 'inward':
            self.finish(now, 'fault', reason)
            return
        self.retries += 1
        self.phase = 'inward' if inward else 'approach'
        self.record('recovery', lane=self.lane, reason=reason, phase=self.phase)

    def scan(self, now):
        if not self.scan_active:
            self.scan_active = True
            self.scan_origin = tuple(self.pose[:2])
        if self.scan_pulses >= self.cfg['max_scan_pulses']:
            self.finish(now, 'fault', 'Tag scan exhausted')
        elif self.command('left', math.pi, now, scan=True):
            self.scan_pulses += 1
        else:
            self.finish(now, 'fault', 'Virtual walls prevent a safe tag scan')

    def resume_after_scan(self, point):
        if self.phase != 'lane':
            return
        start, end = self.lanes[self.lane]
        drift = math.dist(point, self.scan_origin)
        tolerance = self.course.geometry.waypoint_tolerance
        if drift <= tolerance / 2 and point_segment_distance(point, start, end) <= tolerance:
            self.record('recovery', lane=self.lane, reason='Resume from localized stop on lane', phase=self.phase)
            return
        if drift > self.cfg['max_cross_track_m']:
            self.phase = 'approach'
        else:
            direction = 1 if end[0] > start[0] else -1
            progress = min((xy[0] - start[0]) * direction for xy in (point, self.scan_origin))
            backup = self.cfg['reentry_overlap_m'] + tolerance
            self.reentry = (start[0] + direction * max(0., progress - backup), start[1])
            self.phase = 'resume'
        self.record('recovery', lane=self.lane, reason='Re-enter lane after localization scan', phase=self.phase)

    def decide(self, now):
        c = self.cfg
        covariance = self.localizer.P[:3, :3]
        usable = (self.last_tag is not None and now - self.last_tag <= c['max_tag_gap_s']
                  and (self.refresh_at is None or self.last_tag > self.refresh_at)
                  and np.linalg.eigvalsh(covariance[:2, :2])[-1] <= c['max_position_std_m'] ** 2
                  and covariance[2, 2] <= c['max_heading_std_rad'] ** 2)
        if not usable:
            self.scan(now)
            return
        point = tuple(self.pose[:2])
        if self.scan_active:
            self.resume_after_scan(point)
        self.scan_active = False
        self.scan_pulses = 0
        self.refresh_at = None
        if self.run_started is None:
            self.run_started = now
            self.record('run_start', pose=self.pose)
        start, end = self.lanes[self.lane]
        if self.phase == 'lane' and point_segment_distance(point, start, end) > c['max_cross_track_m']:
            self.retry_lane(now, 'Cross-track deviation exceeded lane tolerance')
            return
        goal = {'inward': self.course.geometry.goal, 'approach': start,
                'resume': self.reentry, 'lane': end}[self.phase]
        action, error = action_to_goal(self.pose, goal, self.course.geometry.waypoint_tolerance,
                                       c['heading_tolerance_rad'])
        if action == 'arrived':
            if self.phase == 'inward':
                self.phase = 'approach'
            elif self.phase in ('approach', 'resume'):
                self.phase = 'lane'
                self.record('lane_start', lane=self.lane, pose=self.pose)
            else:
                self.record('lane_complete', lane=self.lane, pose=self.pose)
                self.lane += 1
                self.phase, self.retries = 'approach', 0
                self.refresh_point = None
                if self.lane == len(self.lanes):
                    self.finish(now, 'complete', 'All lanes traversed')
            return
        if not self.command(action, error, now):
            if (action == 'forward' and self.phase != 'inward'
                    and (self.refresh_point is None or math.dist(point, self.refresh_point) > c['reentry_overlap_m'])
                    and self.pulse_clearance('left', 1) > EPS):
                self.refresh_at, self.refresh_point = now, point
                self.record('recovery', lane=self.lane, reason='Refresh localization near virtual wall',
                            phase=self.phase)
                self.scan(now)
                return
            self.retry_lane(now, f'Virtual wall blocked {action} pulse', inward=True)

    def step(self, now, bridge_ready=True, publishers=1):
        dt, self.previous = now - self.previous, now
        if self.outcome is not None or not self.drive:
            return STOP
        if (not math.isfinite(dt) or dt < 0 or (self.motion != STOP and dt >= WATCHDOG - EPS)):
            self.finish(now, 'fault', 'Control timing gap or invalid clock')
        elif publishers > 1 or (not bridge_ready and (self.run_started is not None or self.motion != STOP)):
            self.finish(now, 'fault', 'Competing publisher or lost motor bridge')
        elif not valid_estimate(self.localizer):
            self.finish(now, 'fault', 'Invalid localized pose or covariance')
        elif self.run_started is None and now - self.started > self.cfg['startup_timeout_s']:
            self.finish(now, 'fault', 'Startup timed out waiting for a usable tag and motor bridge')
        elif self.run_started is not None and now - self.run_started > self.cfg['route_timeout_s']:
            self.finish(now, 'fault', 'Coverage run timed out')
        elif self.motion != STOP:
            self.localizer.predict(*self.motion, dt)
            if not valid_estimate(self.localizer):
                self.finish(now, 'fault', 'Invalid predicted pose or covariance')
            else:
                self.ticks_left -= 1
                if self.ticks_left == 0 or now >= self.pulse_deadline - EPS:
                    self.record('pulse_end', start_pose=self.pulse_start, end_pose=self.pose,
                                lane=self.lane, turn=self.motion[1] != 0.)
                    self.stop(now)
        elif bridge_ready and now >= self.next_decision:
            self.decide(now)
        return self.wheels
