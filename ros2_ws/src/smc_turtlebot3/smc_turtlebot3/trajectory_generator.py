"""Reference paths reconstructed from Figures 5 and 6 of the paper.

The paper publishes plots, not machine-readable waypoint/time-series data.
The profiles below are therefore documented digitized approximations.
"""
import bisect
import math

from smc_turtlebot3.smc_core import ReferenceState


def _lerp(a, b, u):
    return a + (b - a) * u


def _catmull_rom(p0, p1, p2, p3, u):
    u2 = u * u
    u3 = u2 * u
    return tuple(
        0.5 * (
            2.0 * p1[i]
            + (-p0[i] + p2[i]) * u
            + (2.0 * p0[i] - 5.0 * p1[i] + 4.0 * p2[i] - p3[i]) * u2
            + (-p0[i] + 3.0 * p1[i] - 3.0 * p2[i] + p3[i]) * u3
        )
        for i in (0, 1)
    )


class PaperTrajectoryGenerator:
    """Generate trajectory I (two-lobed curve) or trajectory II (rounded loop)."""

    def __init__(self, trajectory="trajectory_1", sample_count=4000):
        self.trajectory = trajectory.lower()
        if self.trajectory not in ("trajectory_1", "trajectory_2"):
            raise ValueError("trajectory must be trajectory_1 or trajectory_2")
        self.points = self._build_path(sample_count)
        self._build_arc_table()
        self._align_start_heading()

    def _build_path(self, count):
        points = []
        if self.trajectory == "trajectory_1":
            # Two tangent lobes spanning x=[0,4], y=[-1,1], as in Fig. 5.
            for i in range(count + 1):
                tau = math.pi + 2.0 * math.pi * i / count
                points.append((2.0 + 2.0 * math.cos(tau), math.sin(2.0 * tau)))
        else:
            # Rounded closed path following the geometry in Fig. 5, trajectory II.
            controls = [
                (0.0, 0.0), (1.2, 0.0), (2.8, 0.0), (3.65, 0.15),
                (4.0, 0.8), (4.0, 1.35), (3.75, 1.9), (3.0, 2.0),
                (2.0, 2.0), (1.0, 2.0), (0.25, 1.75), (0.0, 1.0),
                (-0.05, 0.4)
            ]
            n = len(controls)
            segments = max(1, count // n)
            for j in range(n):
                p0 = controls[(j - 1) % n]
                p1 = controls[j]
                p2 = controls[(j + 1) % n]
                p3 = controls[(j + 2) % n]
                for k in range(segments):
                    points.append(_catmull_rom(p0, p1, p2, p3, k / segments))
            points.append(points[0])
        return points

    def _build_arc_table(self):
        self.distance = [0.0]
        self.heading = []
        self.curvature = []
        for i in range(1, len(self.points)):
            x0, y0 = self.points[i - 1]
            x1, y1 = self.points[i]
            ds = math.hypot(x1 - x0, y1 - y0)
            self.distance.append(self.distance[-1] + ds)
        headings = []
        for i in range(len(self.points)):
            a = max(0, i - 1)
            b = min(len(self.points) - 1, i + 1)
            headings.append(math.atan2(
                self.points[b][1] - self.points[a][1],
                self.points[b][0] - self.points[a][0]
            ))
        unwrapped = [headings[0]]
        for angle in headings[1:]:
            delta = (angle - unwrapped[-1] + math.pi) % (2.0 * math.pi) - math.pi
            unwrapped.append(unwrapped[-1] + delta)
        self.heading = unwrapped
        self.curvature = [0.0] * len(self.points)
        for i in range(1, len(self.points) - 1):
            ds = self.distance[i + 1] - self.distance[i - 1]
            if ds > 1e-9:
                self.curvature[i] = (unwrapped[i + 1] - unwrapped[i - 1]) / ds
        self.length = self.distance[-1]

    def _align_start_heading(self):
        self.start_heading = self.heading[0]
        c = math.cos(self.start_heading)
        s = math.sin(self.start_heading)
        x0, y0 = self.points[0]
        rotated = []
        for x, y in self.points:
            dx, dy = x - x0, y - y0
            rotated.append((c * dx + s * dy, -s * dx + c * dy))
        self.points = rotated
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
        if self.trajectory == "trajectory_1":
            knots = [(0.0, 0.0), (2.0, 0.40), (30.0, 0.40), (34.0, 0.0)]
        else:
            knots = [
                (0.0, 0.0), (2.5, 0.60), (5.0, 0.52), (8.0, 0.40),
                (11.0, 0.30), (15.0, 0.30), (18.5, 0.42),
                (22.0, 0.40), (25.0, 0.40), (28.0, 0.0)
            ]
        return max(0.0, self._piecewise(t, knots))

    @property
    def duration(self):
        return 34.0 if self.trajectory == "trajectory_1" else 28.0

    def _path_at_distance(self, distance):
        distance = min(max(0.0, distance), self.length)
        i = min(len(self.distance) - 2, bisect.bisect_right(self.distance, distance) - 1)
        ds = self.distance[i + 1] - self.distance[i]
        u = 0.0 if ds <= 1e-12 else (distance - self.distance[i]) / ds
        x = _lerp(self.points[i][0], self.points[i + 1][0], u)
        y = _lerp(self.points[i][1], self.points[i + 1][1], u)
        theta = _lerp(self.heading[i], self.heading[i + 1], u)
        curvature = _lerp(self.curvature[i], self.curvature[i + 1], u)
        return x, y, theta, curvature

    def sample(self, t):
        t = max(0.0, float(t))
        # Integrate the plotted speed profile numerically to obtain path progress.
        steps = max(1, int(t / 0.01))
        dt = t / steps if steps else 0.0
        distance = 0.0
        for i in range(steps):
            distance += self.speed((i + 0.5) * dt) * dt
        x, y, theta, curvature = self._path_at_distance(distance)
        v = self.speed(t)
        omega = curvature * v
        eps = 0.01
        a = (self.speed(t + eps) - self.speed(max(0.0, t - eps))) / (
            eps + min(eps, t)
        )
        omega_prev = self._path_at_distance(max(0.0, distance - v * eps))[3] * self.speed(max(0.0, t - eps))
        omega_next = self._path_at_distance(min(self.length, distance + v * eps))[3] * self.speed(t + eps)
        alpha = (omega_next - omega_prev) / (2.0 * eps)
        return ReferenceState(
            x=x, y=y, theta=theta, linear_velocity=v,
            angular_velocity=omega, linear_acceleration=a,
            angular_acceleration=alpha,
        )
