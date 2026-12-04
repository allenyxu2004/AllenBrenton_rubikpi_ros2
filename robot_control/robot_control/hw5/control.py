"""Follow coverage waypoints with the HW4 navigator and record lane progress."""

from robot_control.hw4.control import DEFAULTS as HW4_DEFAULTS, NavigationCore

DEFAULTS = dict(
    HW4_DEFAULTS,
    forward_speed_mps=0.3048,
    left_left=-0.46, left_right=0.41, left_rate_rps=1.570796,
    right_left=0.44, right_right=-0.39, right_rate_rps=1.570796,
    max_forward_pulse_s=0.50,
    log_directory='~/.ros/hw5', route_timeout_s=1800.0,
)
del DEFAULTS['planning_timeout_s']


class CoverageCore(NavigationCore):
    def __init__(self, course, drive=False, settings=None, now=0., record=None):
        if drive and not course.surveyed:
            raise ValueError('Drive requires a measured course and footprint (surveyed: true)')
        self.lanes = course.lanes
        self.completed_lanes = 0
        self.pulse_start = None
        self.report = record or (lambda event, **fields: None)
        super().__init__(course.geometry, drive=drive, settings=dict(DEFAULTS, **(settings or {})),
                         now=now, record=self.record_coverage, waypoint_path=course.path)

    @property
    def pose(self):
        return self.localizer.x[:3].tolist()

    def record_coverage(self, event, **fields):
        if event == 'pulse':
            self.pulse_start = self.pose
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
        self.report('pulse_end', start_pose=self.pulse_start, end_pose=self.pose,
                    lane=self.target // 2, turn=self.motion[1] != 0.)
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
