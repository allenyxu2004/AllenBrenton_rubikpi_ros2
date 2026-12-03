"""Survey, robot footprint, and boustrophedon lanes for the empty HW5 course."""

from dataclasses import dataclass
import math
from pathlib import Path

import yaml

from robot_control.hw4.course import Course, EPS, Point, UniqueLoader, numbers, point_segment_distance


@dataclass(frozen=True)
class Footprint:
    vertices: tuple[Point, ...]
    measurement_error: float

    def __post_init__(self):
        vertices = self.vertices
        if not math.isfinite(self.measurement_error) or self.measurement_error < 0:
            raise ValueError('Footprint measurement error must be finite and nonnegative')
        if not 3 <= len(vertices) <= 64 or len(set(vertices)) != len(vertices):
            raise ValueError('Footprint needs 3–64 unique, ordered vertices')
        edges = tuple(zip(vertices, vertices[1:] + vertices[:1]))
        for i, (a, b) in enumerate(edges):
            for j in range(i + 2, len(edges)):
                if i == 0 and j == len(edges) - 1:
                    continue
                if segments_intersect(a, b, *edges[j]):
                    raise ValueError('Footprint edges intersect')
        crosses_ray = sum((a[1] > 0) != (b[1] > 0) and
                          a[0] - a[1] * (b[0] - a[0]) / (b[1] - a[1]) > 0
                          for a, b in edges)
        if not crosses_ray % 2 or self.inscribed_radius <= EPS:
            raise ValueError('Footprint must enclose the reference point and its measurement allowance')

    @property
    def inscribed_radius(self):
        edges = zip(self.vertices, self.vertices[1:] + self.vertices[:1])
        return min(point_segment_distance((0, 0), a, b) for a, b in edges) - self.measurement_error

    @property
    def enclosing_radius(self):
        return max(math.hypot(*vertex) for vertex in self.vertices) + self.measurement_error


def segments_intersect(a, b, c, d):
    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])

    for axis in (0, 1):
        lower = max(min(a[axis], b[axis]), min(c[axis], d[axis]))
        upper = min(max(a[axis], b[axis]), max(c[axis], d[axis]))
        if lower > upper:
            return False
    return side(a, b, c) * side(a, b, d) <= 0 and side(c, d, a) * side(c, d, b) <= 0


@dataclass(frozen=True)
class SweepCourse:
    geometry: Course
    footprint: Footprint
    surveyed: bool
    lane_spacing: float
    position_error: float
    heading_error: float
    pivot_drift: float
    speed_factor: float
    coast: float
    wall_margin: float

    @property
    def lanes(self):
        left, bottom, right, top = self.geometry.inset
        intervals = math.ceil((top - bottom) / self.lane_spacing)
        lanes = []
        for i in range(intervals + 1):
            y = top if i == intervals else bottom + (top - bottom) * i / intervals
            ends = ((left, y), (right, y))
            lanes.append(ends if i % 2 == 0 else ends[::-1])
        return tuple(lanes)

    @property
    def path(self):
        return (self.geometry.start, *(point for lane in self.lanes for point in lane))


def scalar(data, key, minimum=0.0):
    value = data[key]
    if type(value) not in (int, float) or not math.isfinite(value) or value < minimum:
        raise ValueError(f'{key} must be finite and at least {minimum}')
    return float(value)


def from_mapping(data):
    footprint = Footprint(tuple(numbers(vertex, 2) for vertex in data['footprint_xy_m']),
                          scalar(data, 'footprint_error_m'))
    surveyed = data['surveyed']
    if type(surveyed) is not bool:
        raise ValueError('surveyed must be true or false')
    bounds = numbers(data['bounds_m'], 4)
    x, y, heading = numbers(data['start_xy_heading_deg'], 3)
    position_error = scalar(data, 'position_error_m')
    heading_error = scalar(data, 'heading_error_deg')
    if heading_error >= 90:
        raise ValueError('heading_error_deg must be less than 90')
    pivot_drift = scalar(data, 'pivot_drift_m')
    wall_margin = scalar(data, 'wall_margin_m')
    lane_reserve = scalar(data, 'lane_reserve_m')
    lane_spacing = scalar(data, 'lane_spacing_m', .01)
    geometry = Course(bounds=bounds, obstacles=(), start=(x, y), heading=math.radians(heading),
                      goal=((bounds[0] + bounds[2]) / 2, (bounds[1] + bounds[3]) / 2),
                      landmarks={tag: numbers(point, 2) for tag, point in data['landmarks_m'].items()},
                      tag_size=scalar(data, 'tag_size_m', EPS), robot_radius=footprint.enclosing_radius,
                      margin=wall_margin + position_error + pivot_drift + lane_reserve,
                      waypoint_tolerance=scalar(data, 'waypoint_tolerance_m', EPS))
    course = SweepCourse(geometry, footprint, surveyed, lane_spacing, position_error,
                         math.radians(heading_error), pivot_drift,
                         scalar(data, 'speed_factor', 1.0), scalar(data, 'coast_m'), wall_margin)
    if max(bounds[2] - bounds[0], bounds[3] - bounds[1]) / lane_spacing > 1000:
        raise ValueError('Lane spacing would produce more than 1000 intervals')
    points = course.path
    if not all(geometry.feasible(a, b) for a, b in zip(points, points[1:])):
        raise ValueError('Sweep or start connector lies outside reserved free space')
    return course


def read_survey(path):
    with Path(path).open(encoding='utf-8-sig') as stream:
        data = yaml.load(stream, Loader=UniqueLoader)
    return data, from_mapping(data)
