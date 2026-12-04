"""Follow coverage waypoints with the HW4 navigator and record lane progress."""

import math

import numpy as np

from robot_control.hw4.control import DEFAULTS as HW4_DEFAULTS, NavigationCore, PERIOD
from robot_control.slam.trajectory import action_to_heading

DEFAULTS = dict(
    HW4_DEFAULTS,
    forward_speed_mps=0.3048,
    left_left=-0.46, left_right=0.41, left_rate_rps=1.570796,
    right_left=0.44, right_right=-0.39, right_rate_rps=1.570796,
    max_forward_pulse_s=0.50,
    max_position_correction_m=0.30,
    innovation_gate=16.0,
    log_directory='~/.ros/hw5', route_timeout_s=1800.0,
)
del DEFAULTS['planning_timeout_s']

QUARTER_TURN_S = 1.0
TURN_OBSERVATION_TIMEOUT_S = 3.0
MIN_TAG_PAIR_SPACING_M = 0.75
MAX_TAG_PAIR_SPACING_ERROR_M = 0.12
MAX_TURN_HEADING_CORRECTION_RAD = math.pi / 3


class CoverageCore(NavigationCore):
    def __init__(self, course, drive=False, settings=None, now=0., record=None):
        if drive and not course.surveyed:
            raise ValueError('Drive requires a measured course and footprint (surveyed: true)')
        self.lanes = course.lanes
        self.completed_lanes = 0
        self.aligned_lane_target = None
        self.last_pulse_target = None
        self.turn_stopped_at = None
        self.turn_frame_stamp = None
        self.turn_outliers = {}
        self.pulse_start = None
        self.report = record or (lambda event, **fields: None)
        super().__init__(course.geometry, drive=drive, settings=dict(DEFAULTS, **(settings or {})),
                         now=now, record=self.record_coverage, waypoint_path=course.path)

    @property
    def pose(self):
        return self.localizer.x[:3].tolist()

    def observe_tf(self, tf, now, ros_now):
        observation = super().observe_tf(tf, now, ros_now)
        if (observation is None or observation.result != 'outlier' or self.turn_stopped_at is None
                or self.turn_heading_confirmed()):
            return
        if self.turn_frame_stamp != observation.source_stamp_s:
            self.turn_frame_stamp = observation.source_stamp_s
            self.turn_outliers.clear()
        self.recover_turn_heading(observation)
        self.turn_outliers[observation.tag] = np.asarray(observation.measurement)

    def turn_heading_confirmed(self):
        return self.last_tag is not None and self.last_tag >= self.turn_stopped_at + self.cfg['settle_s']

    def recover_turn_heading(self, observation):
        measured = np.asarray(observation.measurement)
        mapped = np.asarray(self.course.landmarks[observation.tag])
        position_limit = self.cfg['max_position_correction_m'] or DEFAULTS['max_position_correction_m']
        for tag, other_measured in self.turn_outliers.items():
            other_mapped = np.asarray(self.course.landmarks[tag])
            measured_delta, mapped_delta = measured - other_measured, mapped - other_mapped
            spacing = math.hypot(*mapped_delta)
            if (spacing < MIN_TAG_PAIR_SPACING_M
                    or abs(math.hypot(*measured_delta) - spacing) > MAX_TAG_PAIR_SPACING_ERROR_M):
                continue
            heading = math.remainder(math.atan2(mapped_delta[1], mapped_delta[0])
                                     - math.atan2(measured_delta[1], measured_delta[0]), math.tau)
            correction = math.remainder(heading - self.localizer.x[2], math.tau)
            if abs(correction) > MAX_TURN_HEADING_CORRECTION_RAD:
                continue
            c, s = math.cos(heading), math.sin(heading)
            rotation = np.array([[c, -s], [s, c]])
            position = (mapped + other_mapped - rotation @ (measured + other_measured)) / 2
            if (math.hypot(*(position - self.localizer.x[:2])) > position_limit
                    or self.course.clearance(position, position) <= self.course.robot_radius + self.course.margin):
                continue
            # Use the pair to aim the next pivot. Only the normal filter updates XY and covariance.
            self.localizer.x[2] = heading
            self.last_tag = observation.captured_at
            self.report('turn_heading_recovered', tags=[tag, observation.tag],
                        source_stamp_s=observation.source_stamp_s, pose=self.pose,
                        pair_position_m=position.tolist(), heading_correction_rad=correction)
            return

    def decide(self, now):
        if self.turn_stopped_at is not None:
            if not self.turn_heading_confirmed():
                if now - self.turn_stopped_at >= TURN_OBSERVATION_TIMEOUT_S:
                    self.fault(now, 'No fresh AprilTag pose after the lane-change turn')
                return
            self.turn_stopped_at = None
        super().decide(now)

    def waypoint_action(self, waypoint):
        if self.target == 1 or self.target == self.aligned_lane_target:
            return super().waypoint_action(waypoint)

        previous = self.points[self.target - 1]
        dx, dy = waypoint[0] - previous[0], waypoint[1] - previous[1]
        length = math.hypot(dx, dy)
        if not length:
            return super().waypoint_action(waypoint)

        x, y, heading = self.pose
        remaining = ((waypoint[0] - x) * dx + (waypoint[1] - y) * dy) / length
        connector = self.target % 2 == 0
        if connector:
            # Complete the short cross-lane move to within half a minimum forward pulse.
            tolerance = min(self.course.waypoint_tolerance,
                            self.cfg['forward_speed_mps'] * self.cfg['min_pulse_s'] / 2)
            if remaining <= tolerance:
                return 'arrived', remaining
        elif remaining <= self.course.waypoint_tolerance:
            return super().waypoint_action(waypoint)

        # Face the planned segment even if the estimated pose is offset from its start.
        action, error = action_to_heading(heading, math.atan2(dy, dx), self.cfg['heading_tolerance_rad'])
        if action != 'arrived':
            return action, error
        if not connector:
            self.aligned_lane_target = self.target
        return 'forward', remaining

    def pulse_ticks(self, action, error, speed):
        # Use the continuous calibration when the first pivot of a new leg is near a quarter turn.
        if (action != 'forward' and self.target > 1 and self.target != self.last_pulse_target
                and math.pi / 4 <= error <= 3 * math.pi / 4):
            return round(QUARTER_TURN_S / PERIOD)
        return super().pulse_ticks(action, error, speed)

    def record_coverage(self, event, **fields):
        if event == 'pulse':
            self.pulse_start = self.pose
            self.last_pulse_target = self.target
        if event == 'run_start':
            self.report(event, pose=self.pose, **fields)
            self.report('lane_start', lane=0, pose=self.pose)
            return
        if event in ('complete', 'fault'):
            fields['completed_lanes'] = self.completed_lanes
            fields.setdefault('reason', 'All lanes traversed')
        self.report(event, **fields)

    def arrive(self, now, points, point, minimum):
        # Even indices start lanes and odd indices end them. Index zero is the surveyed start.
        if self.target % 2:
            self.report('lane_complete', lane=self.completed_lanes, pose=self.pose)
            self.completed_lanes += 1
        else:
            self.report('lane_start', lane=self.completed_lanes, pose=self.pose)
        super().arrive(now, points, point, minimum)

    def end_pulse(self, now):
        turned = self.motion[1] != 0.
        if turned and self.target > 1 and self.target != self.aligned_lane_target:
            self.turn_stopped_at = now
            self.turn_frame_stamp = None
            self.turn_outliers.clear()
        self.report('pulse_end', start_pose=self.pulse_start, end_pose=self.pose,
                    lane=self.target // 2, turn=turned)
        super().end_pulse(now)

    def mark_incomplete(self, now):
        if self.finished:
            return
        self.stop(now)
        self.finished = True
        self.outcome = 'incomplete'
        self.report('incomplete', reason='Shutdown before all lanes were traversed',
                    completed_lanes=self.completed_lanes,
                    run_s=None if self.run_started is None else now - self.run_started)
