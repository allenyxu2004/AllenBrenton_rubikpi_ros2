"""Rasterized swept footprint and conservative full-floor coverage bound."""

import math

import numpy as np

from robot_control.kinematic_control import normalize_angle


class FloorGrid:
    def __init__(self, bounds, resolution):
        if not math.isfinite(resolution) or resolution <= 0:
            raise ValueError('Coverage grid resolution must be positive and finite')
        left, bottom, right, top = bounds
        width, height = (right - left) / resolution, (top - bottom) / resolution
        if not 0 < width <= 2_000_000 or not 0 < height <= 2_000_000:
            raise ValueError('Invalid bounds or coverage grid exceeds two million cells')
        cols = math.ceil(width)
        rows = math.ceil(height)
        if cols * rows > 2_000_000:
            raise ValueError('Coverage grid exceeds two million cells')
        self.x_edges = np.linspace(left, right, cols + 1)
        self.y_edges = np.linspace(bottom, top, rows + 1)
        self.x = (self.x_edges[:-1] + self.x_edges[1:]) / 2
        self.y = (self.y_edges[:-1] + self.y_edges[1:]) / 2
        self.dx, self.dy = (right - left) / cols, (top - bottom) / rows
        self.shape = (rows, cols)

    def guaranteed(self, lanes, radius, tracking_error):
        """Mark only cells wholly inside a nominal swath after subtracting error."""
        if not math.isfinite(tracking_error) or tracking_error < 0:
            raise ValueError('Tracking error bound must be finite and nonnegative')
        mask = np.zeros(self.shape, dtype=bool)
        reach = radius - tracking_error - math.hypot(self.dx, self.dy) / 2
        if reach > 0:
            for (x0, y0), (x1, y1) in lanes:
                dx, dy = self.x[None, :] - x0, self.y[:, None] - y0
                vx, vy = x1 - x0, y1 - y0
                t = np.clip((dx * vx + dy * vy) / (vx * vx + vy * vy), 0, 1)
                mask |= (dx - t * vx) ** 2 + (dy - t * vy) ** 2 <= reach ** 2
        return mask

    def estimated(self, footprint, pulse_poses):
        """Sample rotated outlines within each recorded pulse, leaving gaps between pulses."""
        mask = np.zeros(self.shape, dtype=bool)
        radius = footprint.enclosing_radius
        step = min(self.dx, self.dy) / 2
        edges = tuple(zip(footprint.vertices, footprint.vertices[1:] + footprint.vertices[:1]))
        for start, end in pulse_poses:
            rotation = normalize_angle(end[2] - start[2])
            travel = math.dist(start[:2], end[:2])
            intervals = max(1, math.ceil((travel + abs(rotation) * radius) / step))
            for fraction in np.linspace(0., 1., intervals + 1):
                x, y = (a + fraction * (b - a) for a, b in zip(start[:2], end[:2]))
                heading = start[2] + fraction * rotation
                ix = self.x.searchsorted([x - radius, x + radius])
                iy = self.y.searchsorted([y - radius, y + radius])
                region = mask[iy[0]:iy[1], ix[0]:ix[1]]
                if region.size == 0 or region.all():
                    continue
                dx = self.x[ix[0]:ix[1]][None, :] - x
                dy = self.y[iy[0]:iy[1]][:, None] - y
                cos, sin = math.cos(heading), math.sin(heading)
                forward, left = cos * dx + sin * dy, -sin * dx + cos * dy
                inside = np.zeros_like(region)
                for (ax, ay), (bx, by) in edges:
                    if ay != by:
                        inside ^= ((ay > left) != (by > left)) & (
                            forward < ax + (left - ay) * (bx - ax) / (by - ay))
                region |= inside
        return mask
