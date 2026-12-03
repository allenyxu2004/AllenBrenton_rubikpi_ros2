"""Offline coverage geometry, virtual-wall and HW5 mission tests."""

from dataclasses import replace
import math
from pathlib import Path
from types import SimpleNamespace
import unittest

from test_hw4 import transform

from robot_control.hw5.control import CoverageCore, PERIOD, STOP
from robot_control.hw5.course import Footprint, read_survey
from robot_control.hw5.coverage import FloorGrid

COURSE = Path(__file__).resolve().parents[1] / 'config' / 'hw5_course.yaml'


class CoverageTests(unittest.TestCase):
    def test_layout_and_sweep(self):
        _, course = read_survey(COURSE)
        self.assertEqual(set(course.geometry.landmarks), {0, 2, 3, 4, 5, 6, 7, 8})
        self.assertEqual(course.geometry.bounds, (0, 0, 2.7432, 2.7432))
        self.assertEqual(course.lanes[0][0], course.geometry.inset[:2])
        self.assertAlmostEqual(course.lanes[-1][0][1], course.geometry.inset[3])
        for a, b in zip(course.lanes, course.lanes[1:]):
            self.assertEqual(a[1][0], b[0][0])
            self.assertLessEqual(b[0][1] - a[1][1], course.lane_spacing)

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


class ControllerTests(unittest.TestCase):
    def make_core(self, **settings):
        _, course = read_survey(COURSE)
        events = []
        core = CoverageCore(replace(course, surveyed=True), drive=True, settings=settings,
                            record=lambda event, **fields: events.append((event, fields)))
        return core, events

    def test_dry_config_cannot_move(self):
        _, course = read_survey(COURSE)
        with self.assertRaisesRegex(ValueError, 'measured'):
            CoverageCore(course, drive=True)
        self.assertEqual(CoverageCore(course).step(2), STOP)

    def test_guard_checks_watchdog_and_pivot_envelope(self):
        core, events = self.make_core()
        core.localizer.x[:3] = [.34, 1, math.pi]
        self.assertFalse(core.command('forward', .3, .6))
        self.assertEqual(core.wheels, STOP)
        self.assertTrue(core.command('left', .3, .6))
        core.stop(1.)
        core.localizer.x[0] = .30
        self.assertFalse(core.command('left', .3, 1.6))
        self.assertEqual([event for event, _ in events], ['pulse'])

    def test_missing_tag_and_timing_gap_latch_stop(self):
        core, _ = self.make_core(max_scan_pulses=1)
        self.assertNotEqual(core.step(.61), STOP)  # A checked startup scan.
        self.assertEqual(core.step(.80), STOP)
        self.assertEqual(core.outcome, 'fault')
        self.assertEqual(core.step(10.), STOP)
        core, events = self.make_core(max_scan_pulses=1, max_pulse_s=.05)
        core.step(.61)
        core.step(.66)
        self.assertEqual(core.step(1.27), STOP)
        self.assertEqual(events[-1][1]['reason'], 'Tag scan exhausted')

    def test_completed_sweep_with_synthetic_mapped_observations(self):
        core, events = self.make_core()
        # Supply ideal mapped observations within a simulated forward field of view.
        view = SimpleNamespace(course=core.course.geometry, localizer=core.localizer, cfg=core.cfg)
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
        self.assertTrue(all(fields['residual_clearance_m'] > 0 for event, fields in events if event == 'pulse'))


if __name__ == '__main__':
    unittest.main()
