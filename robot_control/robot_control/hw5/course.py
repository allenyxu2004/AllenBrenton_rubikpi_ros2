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

    @property
    def lanes(self):
        left, bottom, right, top = self.geometry.inset
        x, y = self.geometry.start
        dx, dy = math.cos(self.geometry.heading), math.sin(self.geometry.heading)
        limits = []
        for center, direction, low, high in ((x, dx, left, right), (y, dy, bottom, top)):
            if abs(direction) > EPS:
                edge = high if direction > 0 else low
                limits.append((edge - center) / direction)
        distance = min(limits)
        if distance <= self.geometry.waypoint_tolerance:
            raise ValueError('Surveyed heading needs room for a straight first pass inside the inset')
        first = (self.geometry.start, (x + distance * dx, y + distance * dy))
        exit_y = first[1][1]
        near, far = (bottom, top) if exit_y - bottom <= top - exit_y else (top, bottom)
        first_is_sweep_row = abs(exit_y - y) <= EPS and abs(exit_y - near) <= self.lane_spacing
        if first_is_sweep_row:
            near = exit_y
        intervals = math.ceil(abs(far - near) / self.lane_spacing)
        rows = [near + (far - near) * i / intervals for i in range(int(first_is_sweep_row), intervals)]
        rows.append(far)
        lanes = [first]
        enter_from_right = first[1][0] > (left + right) / 2
        for i, row in enumerate(rows):
            ends = ((left, row), (right, row))
            lanes.append(ends[::-1] if (i % 2 == 0) == enter_from_right else ends)
        return tuple(lanes)

    @property
    def path(self):
        return tuple(point for lane in self.lanes for point in lane)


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
    wall_margin = scalar(data, 'wall_margin_m')
    lane_reserve = scalar(data, 'lane_reserve_m')
    lane_spacing = scalar(data, 'lane_spacing_m', .01)
    geometry = Course(bounds=bounds, obstacles=(), start=(x, y), heading=math.radians(heading), goal=None,
                      landmarks={tag: numbers(point, 2) for tag, point in data['landmarks_m'].items()},
                      tag_size=scalar(data, 'tag_size_m', EPS), robot_radius=footprint.enclosing_radius,
                      margin=wall_margin, planning_reserve=lane_reserve,
                      waypoint_tolerance=scalar(data, 'waypoint_tolerance_m', EPS))
    course = SweepCourse(geometry, footprint, surveyed, lane_spacing)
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
