"""Path projection utilities for disturbance recovery."""
import math


def _wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def project_to_reference_path(
    generator,
    robot_x,
    robot_y,
    robot_theta,
    origin,
    current_distance,
    backtrack_distance=0.35,
    lookahead_distance=0.75,
):
    """Project a world-frame robot pose onto a local, progress-consistent path window.

    The search is deliberately bounded around the paused path progress. This
    prevents a figure-eight crossing from selecting a geometrically close but
    topologically unrelated branch elsewhere on the trajectory.
    """
    if not math.isfinite(current_distance):
        raise ValueError("current_distance must be finite")
    if backtrack_distance < 0.0 or lookahead_distance <= 0.0:
        raise ValueError("Projection window distances must be positive")

    x0, y0, yaw0 = origin
    dx = robot_x - x0
    dy = robot_y - y0
    c, s = math.cos(yaw0), math.sin(yaw0)
    local_x = c * dx + s * dy
    local_y = -s * dx + c * dy
    local_heading = _wrap_angle(robot_theta - yaw0)

    current_s = max(0.0, min(generator.length, current_distance))
    search_start = max(0.0, current_s - backtrack_distance)
    search_end = min(generator.length, current_s + lookahead_distance)
    expected_heading = generator._path_at_distance(current_s)[2]

    best_score = float("inf")
    best_s = current_s
    best_distance = float("inf")

    for index in range(len(generator.points) - 1):
        segment_start = generator.distance[index]
        segment_end = generator.distance[index + 1]
        lo = max(search_start, segment_start)
        hi = min(search_end, segment_end)
        if hi <= lo:
            continue

        ax, ay, _, _ = generator._path_at_distance(lo)
        bx, by, _, _ = generator._path_at_distance(hi)
        vx, vy = bx - ax, by - ay
        denom = vx * vx + vy * vy
        fraction = 0.0 if denom <= 1e-12 else (
            (local_x - ax) * vx + (local_y - ay) * vy
        ) / denom
        fraction = max(0.0, min(1.0, fraction))
        px, py = ax + fraction * vx, ay + fraction * vy
        candidate_s = lo + fraction * (hi - lo)
        distance = math.hypot(local_x - px, local_y - py)
        tangent_heading = generator._path_at_distance(candidate_s)[2]

        progress_error = abs(candidate_s - current_s)
        reference_heading_error = abs(
            _wrap_angle(tangent_heading - expected_heading)
        )
        robot_heading_error = abs(
            _wrap_angle(tangent_heading - local_heading)
        )

        score = (
            distance
            + 0.40 * progress_error
            + 0.25 * reference_heading_error
            + 0.03 * robot_heading_error
        )
        if score < best_score:
            best_score = score
            best_s = candidate_s
            best_distance = distance

    if not math.isfinite(best_distance):
        raise RuntimeError("No valid path segment found in the recovery window")

    return best_s, best_distance
