"""Reference paths for the paper's figure-eight and an added circle.

The paper provides plotted paths and velocity curves, not waypoint files.
The figure-eight geometry is reconstructed from Fig. 5 (Trajectory I).
The circle is an additional experiment requested for this Burger adaptation.
"""
import bisect
import math
from smc_turtlebot3.smc_core import ReferenceState


def _lerp(a, b, u):
    return a + (b - a) * u


def _catmull_rom(p0, p1, p2, p3, u):
    u2, u3 = u * u, u * u * u
    return tuple(
        0.5 * (
            2 * p1[i] + (-p0[i] + p2[i]) * u
            + (2 * p0[i] - 5 * p1[i] + 4 * p2[i] - p3[i]) * u2
            + (-p0[i] + 3 * p1[i] - 3 * p2[i] + p3[i]) * u3
        )
        for i in (0, 1)
    )


class PaperTrajectoryGenerator:
    def __init__(self, trajectory="figure_eight", sample_count=5000):
        aliases = {"trajectory_1": "figure_eight", "trajectory_2": "paper_trajectory_2"}
        self.trajectory = aliases.get(trajectory.lower(), trajectory.lower())
        allowed = ("figure_eight", "circle", "paper_trajectory_2")
        if self.trajectory not in allowed:
            raise ValueError(f"trajectory must be one of {allowed}")
        self.points = self._build_path(sample_count)
        self._build_arc_table()
        self._align_start_heading()

    def _build_path(self, count):
        points = []
        if self.trajectory == "figure_eight":
            # Same overall proportions as Trajectory I in the paper's Fig. 5.
            for i in range(count + 1):
                tau = 2.0 * math.pi * i / count
                points.append((2.0 - 2.0 * math.cos(tau), math.sin(2.0 * tau)))
        elif self.trajectory == "circle":
            radius = 1.0
            for i in range(count + 1):
                tau = 2.0 * math.pi * i / count
                points.append((radius * (1.0 - math.cos(tau)), radius * math.sin(tau)))
        else:
            controls = [
                (0, 0), (1.2, 0), (2.8, 0), (3.65, 0.15),
                (4, 0.8), (4, 1.35), (3.75, 1.9), (3, 2),
                (2, 2), (1, 2), (0.25, 1.75), (0, 1), (-0.05, 0.4),
            ]
            segments = max(1, count // len(controls))
            for j in range(len(controls)):
                p0 = controls[(j - 1) % len(controls)]
                p1 = controls[j]
                p2 = controls[(j + 1) % len(controls)]
                p3 = controls[(j + 2) % len(controls)]
                for k in range(segments):
                    points.append(_catmull_rom(p0, p1, p2, p3, k / segments))
            points.append(points[0])
        return points

    def _build_arc_table(self):
        self.distance = [0.0]
        for i in range(1, len(self.points)):
            dx = self.points[i][0] - self.points[i - 1][0]
            dy = self.points[i][1] - self.points[i - 1][1]
            self.distance.append(self.distance[-1] + math.hypot(dx, dy))

        headings = []
        last = len(self.points) - 1
        for i in range(len(self.points)):
            a = (i - 1) % last
            b = (i + 1) % last
            dx = self.points[b][0] - self.points[a][0]
            dy = self.points[b][1] - self.points[a][1]
            headings.append(math.atan2(dy, dx))

        self.heading = [headings[0]]
        for heading in headings[1:]:
            delta = (heading - self.heading[-1] + math.pi) % (2.0 * math.pi) - math.pi
            self.heading.append(self.heading[-1] + delta)

        self.curvature = [0.0] * len(self.points)
        for i in range(1, len(self.points) - 1):
            ds = self.distance[i + 1] - self.distance[i - 1]
            if ds > 1e-9:
                self.curvature[i] = (self.heading[i + 1] - self.heading[i - 1]) / ds
        self.curvature[0] = self.curvature[1]
        self.curvature[-1] = self.curvature[-2]
        self.length = self.distance[-1]

    def _align_start_heading(self):
        self.start_heading = self.heading[0]
        c, s = math.cos(self.start_heading), math.sin(self.start_heading)
        x0, y0 = self.points[0]
        self.points = [
            (c * (x - x0) + s * (y - y0), -s * (x - x0) + c * (y - y0))
            for x, y in self.points
        ]
        self.heading = [h - self.start_heading for h in self.heading]

    @staticmethod
    def _piecewise(t, knots):
        if t <= knots[0][0]:
            return knots[0][1]
        for (ta, va), (tb, vb) in zip(knots, knots[1:]):
            if t <= tb:
                return _lerp(va, vb, (t - ta) / (tb - ta))
        return knots[-1][1]

    def speed(self, t):
        if self.trajectory == "figure_eight":
            knots = [(0, 0), (2, 0.16), (4, 0.20), (60, 0.20), (64, 0)]
        elif self.trajectory == "circle":
            knots = [(0, 0), (2, 0.16), (4, 0.18), (35, 0.18), (37, 0)]
        else:
            knots = [(0, 0), (2.5, 0.20), (5, 0.18), (8, 0.16),
                     (11, 0.14), (15, 0.14), (18.5, 0.18), (22, 0.18),
                     (25, 0.18), (28, 0)]
        return max(0.0, self._piecewise(t, knots))

    @property
    def duration(self):
        if self.trajectory == "figure_eight":
            return 64.0
        if self.trajectory == "circle":
            return 37.0
        return 28.0

    def _path_at_distance(self, distance):
        distance = min(max(0.0, distance), self.length)
        i = min(len(self.distance) - 2, bisect.bisect_right(self.distance, distance) - 1)
        ds = self.distance[i + 1] - self.distance[i]
        u = 0.0 if ds <= 1e-12 else (distance - self.distance[i]) / ds
        return (
            _lerp(self.points[i][0], self.points[i + 1][0], u),
            _lerp(self.points[i][1], self.points[i + 1][1], u),
            _lerp(self.heading[i], self.heading[i + 1], u),
            _lerp(self.curvature[i], self.curvature[i + 1], u),
        )

    def sample(self, t):
        t = max(0.0, float(t))
        steps = max(1, int(t / 0.02))
        dt = t / steps
        distance = sum(self.speed((i + 0.5) * dt) * dt for i in range(steps))
        x, y, theta, curvature = self._path_at_distance(distance)
        velocity = self.speed(t)
        omega = curvature * velocity

        eps = 0.01
        before_t = max(0.0, t - eps)
        after_t = t + eps
        acceleration = (self.speed(after_t) - self.speed(before_t)) / max(1e-9, after_t - before_t)
        before_d = self._path_at_distance(max(0.0, distance - velocity * eps))[3]
        after_d = self._path_at_distance(min(self.length, distance + velocity * eps))[3]
        before_w = before_d * self.speed(before_t)
        after_w = after_d * self.speed(after_t)
        angular_acceleration = (after_w - before_w) / (2.0 * eps)

        return ReferenceState(
            x, y, theta, velocity, omega, acceleration, angular_acceleration
        )
