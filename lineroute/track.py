"""Polyline track geometry for WRO line-following simulation."""
from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Projection:
    along: float
    signed_offset: float
    segment: int


class Track:
    """A piecewise-linear centerline with signed left-positive offset."""

    def __init__(self, points):
        cleaned = []
        for point in points:
            if len(point) != 2:
                raise ValueError("each track point must be (x, y)")
            x, y = float(point[0]), float(point[1])
            if not (math.isfinite(x) and math.isfinite(y)):
                raise ValueError("track coordinates must be finite")
            if not cleaned or math.hypot(x - cleaned[-1][0], y - cleaned[-1][1]) > 1e-9:
                cleaned.append((x, y))
        if len(cleaned) < 2:
            raise ValueError("track needs at least two distinct points")
        segments = []
        cumulative = [0.0]
        total = 0.0
        for (ax, ay), (bx, by) in zip(cleaned, cleaned[1:]):
            length = math.hypot(bx - ax, by - ay)
            segments.append((ax, ay, bx, by, length))
            total += length
            cumulative.append(total)
        if total < 1e-6:
            raise ValueError("track length is too small")
        self.points = tuple(cleaned)
        self._segments = tuple(segments)
        self._cumulative = tuple(cumulative)
        self.length = total

    def project(self, x, y):
        """Return nearest centerline projection, arc position and signed offset (left positive)."""
        x, y = float(x), float(y)
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError("query point must be finite")
        best = None
        for index, (ax, ay, bx, by, length) in enumerate(self._segments):
            dx, dy = bx - ax, by - ay
            t = ((x - ax) * dx + (y - ay) * dy) / (length * length)
            t = max(0.0, min(1.0, t))
            fx, fy = ax + t * dx, ay + t * dy
            d2 = (x - fx) ** 2 + (y - fy) ** 2
            if best is None or d2 < best[0]:
                tx, ty = dx / length, dy / length
                cross = tx * (y - fy) - ty * (x - fx)
                best = (d2, self._cumulative[index] + t * length, cross, index)
        return Projection(best[1], best[2], best[3])

    def point_at(self, distance):
        """Return (x, y, heading, tangent_x, tangent_y) at an arc-length distance, clamped to the route."""
        distance = float(distance)
        if not math.isfinite(distance):
            raise ValueError("distance must be finite")
        distance = max(0.0, min(self.length, distance))
        for index, (ax, ay, bx, by, length) in enumerate(self._segments):
            if distance <= self._cumulative[index + 1] or index == len(self._segments) - 1:
                t = (distance - self._cumulative[index]) / length
                tx, ty = (bx - ax) / length, (by - ay) / length
                return ax + t * (bx - ax), ay + t * (by - ay), math.atan2(ty, tx), tx, ty
        raise RuntimeError("unreachable")
