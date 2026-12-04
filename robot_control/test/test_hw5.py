"""Offline coverage geometry, virtual-wall and HW5 mission tests."""

from dataclasses import replace
import math
from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np

from test_hw4 import transform

from robot_control.hw4.control import PERIOD, STOP
from robot_control.hw5.control import CoverageCore
from robot_control.hw5.course import Footprint, read_survey
from robot_control.hw5.coverage import FloorGrid

COURSE = Path(__file__).resolve().parents[1] / 'config' / 'hw5_course.yaml'


class CoverageTests(unittest.TestCase):
    def test_layout_and_sweep(self):
        _, course = read_survey(COURSE)
        self.assertEqual(course.geometry.landmarks, {
            0: (0.4572, 2.7432),
            2: (2.2860, 2.7432),
            3: (2.7432, 2.2860),
            4: (2.7432, 0.4572),
            5: (2.2860, 0.0),
            7: (0.4572, 0.0),
            8: (0.0, 0.4572),
            9: (0.0, 2.2860),
            21: (1.3716, 2.7432),
            22: (2.7432, 1.3716),
            23: (1.3716, 0.0),
            24: (0.0, 1.3716),
        })
        self.assertEqual(course.geometry.bounds, (0, 0, 2.7432, 2.7432))
        self.assertEqual(course.geometry.start, (0.4572, 0.4572))
        self.assertEqual(course.lane_spacing, .30)
        lateral = [y for _, y in course.footprint.vertices]
        self.assertAlmostEqual(max(lateral) - min(lateral), .35)
        self.assertIsNone(course.geometry.goal)
        self.assertEqual(course.lanes[0], (course.geometry.start,
                                           (course.geometry.inset[2], course.geometry.start[1])))
        self.assertEqual(course.lanes[1][0][0], course.geometry.inset[2])
        self.assertGreater(course.lanes[1][0][1], course.lanes[0][1][1])
        rows = [a[1] for a, _ in course.lanes]
        self.assertAlmostEqual(rows[0], course.geometry.start[1])
        self.assertAlmostEqual(rows[-1], course.geometry.inset[3])
        self.assertTrue(all(0 < b - a <= course.lane_spacing for a, b in zip(rows, rows[1:])))
        for a, b in zip(course.lanes, course.lanes[1:]):
            self.assertEqual(a[1][0], b[0][0])

    def test_polygon_radii_and_invalid_outline(self):
        footprint = Footprint(((-.2, -.1), (.2, -.1), (.2, .1), (-.2, .1)), .01)
        self.assertAlmostEqual(footprint.inscribed_radius, .09)
        self.assertAlmostEqual(footprint.enclosing_radius, math.hypot(.2, .1) + .01)
        with self.assertRaisesRegex(ValueError, 'intersect'):
            Footprint(((-.2, -.1), (.2, .1), (.2, -.1), (-.2, .1)), 0.)

    def test_estimate_uses_outline_and_never_bridges_pose_corrections(self):
        footprint = Footprint(((-.2, -.1), (.2, -.1), (.2, .1), (-.2, .1)), 0.)
        grid = FloorGrid((0, 0, 2, 2), .005)
        pulses = [((.5, 1., 0.), (.6, 1., 0.)),
                  ((1.5, 1., math.pi / 2), (1.5, 1.1, math.pi / 2))]
        visited = grid.estimated(footprint, pulses)
        self.assertAlmostEqual(visited.mean() * 4, 2 * .5 * .2, delta=.002)
        self.assertFalse(visited[:, grid.x.searchsorted(1.)].any())

    def test_conservative_full_floor_bound(self):
        grid = FloorGrid((0, 0, 9, 9), .05)
        lanes = [((.5, .5 + .5 * i), (8.5, .5 + .5 * i)) for i in range(17)]
        full = grid.guaranteed(lanes, .65, .1)
        self.assertGreaterEqual(full.mean(), .9)
        partial = grid.guaranteed(lanes[:1], .65, .1)
        self.assertLess(partial.mean(), full.mean())
        self.assertFalse(grid.guaranteed(lanes, .1, .1).any())
        diagonal = grid.guaranteed([((1., 1.), (8., 8.))], .2, .05)
        self.assertTrue(diagonal[80, 80])
        self.assertFalse(diagonal[80, 100])


class ControllerTests(unittest.TestCase):
    def make_core(self, course=None, *, drive=True, **settings):
        if course is None:
            _, course = read_survey(COURSE)
        events = []
        core = CoverageCore(replace(course, surveyed=True), drive=drive, settings=settings,
                            record=lambda event, **fields: events.append((event, fields)))
        return core, events

    def test_dry_config_cannot_move(self):
        _, course = read_survey(COURSE)
        with self.assertRaisesRegex(ValueError, 'measured'):
            CoverageCore(course, drive=True)
        self.assertEqual(CoverageCore(course).step(2), STOP)

    def test_wall_margin_latches_stop_before_turning(self):
        core, events = self.make_core()
        core.step(.61)
        core.localizer.x[:3] = [.23, 1, math.pi]
        self.assertEqual(core.step(.66), STOP)
        self.assertEqual(core.outcome, 'fault')
        self.assertFalse(any(event == 'pulse' for event, _ in events))
        self.assertIn('wall margin', events[-1][1]['reason'])

    def test_timing_gap_latches_stop(self):
        core, _ = self.make_core()
        core.step(.61)
        self.assertNotEqual(core.step(.66), STOP)
        self.assertEqual(core.step(.85), STOP)
        self.assertEqual(core.outcome, 'fault')
        self.assertEqual(core.step(10.), STOP)

    def test_forward_pulse_refreshes_for_ten_ticks_then_stops(self):
        core, events = self.make_core()
        core.step(.61)
        for tick in range(10):
            self.assertEqual(core.step(.66 + tick * PERIOD), (.25, .20))
        self.assertEqual(core.step(.66 + 10 * PERIOD), STOP)
        pulse, = (fields for event, fields in events if event == 'pulse')
        self.assertEqual(pulse['ticks'], 10)
        self.assertEqual(pulse['duration_s'], .50)

    def test_rotation_pulse_stays_at_three_ticks(self):
        for heading, action in ((-math.pi / 2, 'left'), (math.pi / 2, 'right')):
            with self.subTest(action=action):
                core, events = self.make_core()
                core.localizer.x[2] = heading
                core.step(.61)
                core.step(.66)
                pulse, = (fields for event, fields in events if event == 'pulse')
                self.assertEqual(pulse['action'], action)
                self.assertEqual(pulse['ticks'], 3)

    def test_forward_pulse_shortens_at_a_waypoint(self):
        core, events = self.make_core()
        x, y = core.points[1]
        core.localizer.x[:3] = [x - .09, y, 0.]
        core.step(.61)
        core.step(.66)
        pulse, = (fields for event, fields in events if event == 'pulse')
        self.assertEqual(pulse['action'], 'forward')
        self.assertEqual(pulse['ticks'], 6)

    def test_lane_change_turns_translates_then_turns_back(self):
        core, events = self.make_core()
        lane_end_x, lane_end_y = core.points[1]
        core.localizer.position_anchored = False
        core.localizer.x[:3] = [lane_end_x - .04, lane_end_y, 0.]

        for tick in range(1, 401):
            now = tick * PERIOD
            if core.turn_stopped_at is not None and now >= core.turn_stopped_at + core.cfg['settle_s']:
                tag = 2 if core.target == 2 else 24
                core.observe_tf(transform(core, now, tag=tag), now, now)
            core.step(now)
            if core.target == 3 and core.motion[0] > 0:
                break

        for waypoint in (2, 3):
            first_pivot = next(fields for event, fields in events
                               if event == 'pulse' and fields['waypoint'] == waypoint)
            self.assertEqual(first_pivot['duration_s'], 1.)
        connector_actions = [fields['action'] for event, fields in events
                             if event == 'pulse' and fields['waypoint'] == 2]
        return_actions = [fields['action'] for event, fields in events
                          if event == 'pulse' and fields['waypoint'] == 3]
        for actions in (connector_actions, return_actions):
            first_forward = actions.index('forward')
            self.assertGreater(first_forward, 0)
            self.assertTrue(all(action == 'left' for action in actions[:first_forward]))
        connector_move = next(fields for event, fields in events
                              if event == 'pulse_end' and fields['lane'] == 1 and not fields['turn'])
        self.assertAlmostEqual(connector_move['start_pose'][2], math.pi / 2, delta=.10)
        lane_start = next(fields['pose'] for event, fields in events
                          if event == 'lane_start' and fields['lane'] == 1)
        self.assertAlmostEqual(lane_start[1], core.points[2][1], delta=.015)
        self.assertAlmostEqual(lane_start[0], lane_end_x - .04, delta=.015)
        self.assertAlmostEqual(abs(core.pose[2]), math.pi, delta=.10)

    def test_lane_turn_retries_after_a_fresh_undershoot_observation(self):
        core, events = self.make_core()
        x, y = core.points[1]
        core.target = 2
        core.localizer.position_anchored = False
        core.localizer.x[:3] = [x, y, 0.]
        core.step(.61)
        for tick in range(20):
            self.assertEqual(core.step(.66 + tick * PERIOD), (-.46, .41))
        self.assertEqual(core.step(1.66), STOP)
        self.assertEqual(core.step(2.31), STOP)

        # A fresh tag measures a turn that physically ended 20 degrees short.
        measured_pose = core.localizer.x.copy()
        measured_pose[2] -= math.radians(20)
        view = SimpleNamespace(course=core.course, cfg=core.cfg,
                               localizer=SimpleNamespace(x=measured_pose))
        core.localizer.P[:3, :3] = np.diag([.001, .001, .10])
        core.observe_tf(transform(view, 2.35, tag=2), 2.35, 2.35)
        self.assertEqual(events[-1][1]['result'], 'updated')
        self.assertEqual(core.step(2.36), (-.46, .41))
        self.assertEqual(events[-1][1]['duration_s'], 3 * PERIOD)
        core.step(2.41)
        core.step(2.46)
        self.assertEqual(core.step(2.51), STOP)
        self.assertEqual(core.step(3.20), STOP)
        self.assertEqual(core.step(5.55), STOP)
        self.assertIn('No fresh AprilTag pose', events[-1][1]['reason'])

    def test_lane_turn_recovers_heading_from_two_outliers_in_one_frame(self):
        core, events = self.make_core(innovation_gate=9.21)
        core.step(.61)
        core.target = 9
        core.stop(1.)
        core.turn_stopped_at = 1.
        core.localizer.position_anchored = False
        core.localizer.x[:3] = [.38, 1.52, 0.]
        core.localizer.P[:3, :3] = np.diag([.005, .005, .025])
        predicted_covariance = core.localizer.P.copy()
        view = SimpleNamespace(course=core.course, cfg=core.cfg,
                               localizer=SimpleNamespace(x=[.36, 1.59, math.radians(32.5)]))

        core.observe_tf(transform(view, 1.6, tag=21), 1.6, 1.6)
        self.assertEqual(events[-1][1]['result'], 'outlier')
        core.observe_tf(transform(view, 1.7, tag=22), 1.7, 1.7)
        self.assertEqual(events[-1][1]['result'], 'outlier')
        self.assertIsNone(core.last_tag)
        self.assertEqual(core.step(1.71), STOP)

        core.observe_tf(transform(view, 1.71, tag=21, stamp=1.7), 1.71, 1.71)
        self.assertEqual(events[-2][1]['result'], 'outlier')
        self.assertEqual(events[-1][0], 'turn_heading_recovered')
        self.assertAlmostEqual(math.degrees(core.pose[2]), 32.5)
        self.assertEqual(core.pose[:2], [.38, 1.52])
        np.testing.assert_array_equal(core.localizer.P, predicted_covariance)
        self.assertEqual(core.step(1.76), (.44, -.39))
        self.assertEqual(events[-1][1]['ticks'], 3)

    def test_missing_tag_keeps_advancing_past_old_scan_timeout(self):
        core, events = self.make_core()
        core.step(.61)
        wheels = core.step(.66)
        self.assertTrue(all(wheel > 0 for wheel in wheels))
        for tick in range(1, 201):
            core.step(.66 + tick * PERIOD)
        pulses = [fields for event, fields in events if event == 'pulse']
        self.assertTrue(pulses)
        self.assertTrue(all(pulse['action'] == 'forward' for pulse in pulses))
        self.assertIsNone(core.outcome)
        self.assertIsNone(core.last_tag)
        self.assertIsNone(core.executor)
        self.assertEqual(core.target, 1)
        self.assertGreater(core.pose[0], core.course.start[0] + .35)

    def test_large_tag_position_correction_keeps_prior_pose_and_covariance(self):
        core, events = self.make_core(drive=False)
        core.localizer.position_anchored = False
        core.localizer.P[:2, :2] = np.eye(2) * .25
        prior_pose = core.localizer.x.copy()
        prior_covariance = core.localizer.P.copy()

        large = transform(core, .6, tag=22)
        large.transform.translation.x += .60
        core.observe_tf(large, .6, .6)
        event, observation = events[-1]
        self.assertEqual(event, 'observation')
        self.assertEqual(observation['result'], 'position_jump')
        diagnostics = observation['diagnostics']
        self.assertLess(diagnostics['squared_mahalanobis'], diagnostics['gate_threshold'])
        self.assertGreater(diagnostics['position_correction_m'], .50)
        np.testing.assert_array_equal(core.localizer.x, prior_pose)
        np.testing.assert_array_equal(core.localizer.P, prior_covariance)
        self.assertIsNone(core.last_tag)

        small = transform(core, .7, tag=22)
        small.transform.translation.x += .05
        core.observe_tf(small, .7, .7)
        self.assertEqual(events[-1][1]['result'], 'updated')
        self.assertGreater(core.pose[1], prior_pose[1])
        self.assertAlmostEqual(core.last_tag, .7)

    def test_large_tag_position_correction_stops_driving(self):
        core, events = self.make_core()
        core.step(.61)
        core.localizer.position_anchored = False
        core.localizer.P[:2, :2] = np.eye(2) * .25
        large = transform(core, .65, tag=22)
        large.transform.translation.x += .60
        core.observe_tf(large, .65, .65)

        self.assertEqual(events[-2][1]['result'], 'position_jump')
        self.assertEqual(core.outcome, 'fault')
        self.assertIn('would move the position estimate', events[-1][1]['reason'])
        self.assertEqual(core.step(.70), STOP)

    def test_completed_sweep_with_synthetic_mapped_observations(self):
        core, events = self.make_core()
        # Supply ideal mapped observations within a simulated forward field of view.
        view = SimpleNamespace(course=core.course, localizer=core.localizer, cfg=core.cfg)
        for tick in range(1, 24001):
            now = tick * PERIOD
            if tick % 2 == 0 and core.motion == STOP and now >= core.stopped_at + core.cfg['settle_s']:
                x, y, heading = core.pose
                for tag, (tx, ty) in view.course.landmarks.items():
                    bearing = math.remainder(math.atan2(ty - y, tx - x) - heading, math.tau)
                    if math.hypot(tx - x, ty - y) >= .25 and abs(bearing) < .5:
                        core.observe_tf(transform(view, now, tag=tag), now, now)
            wheels = core.step(now)
            if core.outcome is not None:
                break
        self.assertEqual(core.outcome, 'complete')
        self.assertEqual(wheels, STOP)
        self.assertEqual([fields['lane'] for event, fields in events if event == 'lane_complete'],
                         list(range(len(core.lanes))))
        arrived = [fields['target'] for event, fields in events if event == 'waypoint']
        self.assertEqual(arrived, list(range(1, len(core.points) - 1)))


if __name__ == '__main__':
    unittest.main()
