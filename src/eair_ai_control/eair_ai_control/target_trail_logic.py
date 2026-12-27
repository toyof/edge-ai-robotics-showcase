"""Trail of a followed target: memory, heading, and goal retreat (stdlib only).

When a robot follows a moving target (a person, a vehicle) and loses sight of it,
the only thing it knows is where the target *was*.  This module keeps that
memory and answers three questions that were each answered wrongly at first on a
real robot:

* :class:`TargetTrail` -- a short, time-bounded breadcrumb trail of measured
  target positions, and a following goal "``standoff`` metres behind the target
  along the path it actually walked".
* :func:`trail_heading` -- which way was the target going?  Measured by the
  *consistency of direction* (mean resultant length R, 0..1), not by net
  displacement.
* :func:`retreat_goal_to_free` -- pull a predicted goal back along the predicted
  line until it is on free space.

Pitfalls (each cost a failed run on the robot):

* **Net displacement cannot judge direction.**  A person who walks back and forth
  has a large net displacement with the direction reversed, so any distance
  threshold passes; the robot ran in the *opposite* direction twice and
  approached obstacles.  The old estimate used only the oldest and newest points
  and ignored the path between them.  ``R`` (sum of segment vectors divided by
  path length) is 1.0 for a straight walk and falls to 0 for a round trip.
  It is dimensionless, so its threshold does not depend on the environment.
  Known limit: weights are uniform, so a turn in the last second is still
  averaged with the long straight part before it.
* **Prune relative to the newest crumb, not to the clock.**  Crumbs are added only
  while the target is visible, so the newest crumb *is* the last sighting and the
  buffer freezes while the target is lost.  Pruning against the current time
  threw away 4.5 of 5.0 seconds of trail during the confirm-and-look pause, so
  almost no trail was left exactly when the heading was needed.
* **Goals can land in walls.**  Of three predicted goals, two were on occupied
  cells or deep in unknown space, the planner accepted them and drove in until a
  safety stop.  Retreat along the predicted line (not sideways): moving sideways
  keeps the direction but can name a different room or corridor.
* **The goal must be on the trail, not on the target.**  Aiming at the target's
  position put the goal on the target's own reflection in the range scan; a point
  on the trail is where the target already was, hence free space.

History and evidence: ``docs/design_notes.md`` T-27, T-47, T-48, N19-15, RF-8b.
"""

import math
from collections import deque
from typing import Callable, Deque, List, Optional, Tuple

__all__ = ['TargetTrail', 'trail_heading', 'retreat_goal_to_free']


def trail_heading(
    points: List[Tuple[float, float]],
) -> Optional[Tuple[float, float, float, int]]:
    """Return ``(ux, uy, consistency, segments)`` for a trail, oldest point first.

    ``(ux, uy)`` is the unit direction of the summed segment vectors and
    ``consistency`` is R in [0, 1] (sum of segment vectors / path length; 1.0
    straight, 0.0 cancelling).  Returns None with fewer than two distinct points;
    returns ``(0.0, 0.0, 0.0, segments)`` when the segments cancel exactly.
    """
    if len(points) < 2:
        return None
    sum_x = 0.0
    sum_y = 0.0
    path_len = 0.0
    segments = 0
    for (px, py), (nx, ny) in zip(points, points[1:]):
        dx = nx - px
        dy = ny - py
        seg = math.hypot(dx, dy)
        if seg < 1e-9:
            continue
        sum_x += dx
        sum_y += dy
        path_len += seg
        segments += 1
    if segments == 0 or path_len < 1e-9:
        return None
    mag = math.hypot(sum_x, sum_y)
    if mag < 1e-9:
        return (0.0, 0.0, 0.0, segments)
    return (sum_x / mag, sum_y / mag, mag / path_len, segments)


def retreat_goal_to_free(
    goal: Tuple[float, float, float],
    last_seen: Tuple[float, float],
    is_free: Callable[[float, float], bool],
    step: float = 0.1,
) -> Tuple[Tuple[float, float, float], bool]:
    """Pull ``goal`` back toward ``last_seen`` until ``is_free(x, y)`` holds.

    Walks the straight segment from the goal to the last sighting in ``step``
    steps and returns the first free point (keeping the goal's yaw); falls back
    to ``last_seen`` (where the target really was).  Returns ``(goal, moved)``.
    """
    gx, gy, gyaw = goal
    if is_free(gx, gy):
        return (goal, False)
    lx, ly = last_seen
    dx = lx - gx
    dy = ly - gy
    span = math.hypot(dx, dy)
    if span < 1e-9 or step <= 0.0:
        return ((lx, ly, gyaw), True)
    ux = dx / span
    uy = dy / span
    walked = step
    while walked < span:
        cx = gx + ux * walked
        cy = gy + uy * walked
        if is_free(cx, cy):
            return ((cx, cy, gyaw), True)
        walked += step
    return ((lx, ly, gyaw), True)


def limit_goal_distance(
    goal: Tuple[float, float, float],
    robot_xy: Tuple[float, float],
    max_dist_m: float,
) -> Tuple[Tuple[float, float, float], bool]:
    """Bring a goal farther than ``max_dist_m`` from the robot back to that distance.

    N24-99d-f7-o: a monocular distance estimate errs more the farther the person is
    (0.7-1 m at 4 m), and the trail-follow goal used it uncapped, so goals landed beyond
    the corridor wall.  The point stays on the robot-to-goal line and keeps the goal's
    yaw; the robot closes in and re-observes.  ``max_dist_m <= 0`` disables the limit.
    Returns ``(goal, moved)``.
    """
    if max_dist_m <= 0.0:
        return (goal, False)
    gx, gy, gyaw = goal
    rx, ry = robot_xy
    dist = math.hypot(gx - rx, gy - ry)
    if dist <= max_dist_m:
        return (goal, False)
    ratio = max_dist_m / dist
    return ((rx + (gx - rx) * ratio, ry + (gy - ry) * ratio, gyaw), True)


def pull_goal_toward_robot(
    goal: Tuple[float, float, float],
    robot_xy: Tuple[float, float],
    is_outside: Callable[[float, float], bool],
    is_free: Callable[[float, float], bool],
    step: float = 0.05,
) -> Tuple[Tuple[float, float, float], bool]:
    """Pull a goal that lies outside the room back toward the robot.

    N24-99d-f7-l: a far person estimate (about 4 m, Depth-Anything) landed 0.3-0.6 m
    beyond the corridor wall although the person stood inside the corridor; Nav2 could
    not reach it and the robot kept spinning.  Only a goal whose own cell is outside
    (``is_outside``: occupied or unknown) is moved.  A goal merely close to a wall
    stays where it is: triggering on the robot-sized ``is_free`` box pulled goals
    inside the corridor 0.2-1.2 m short and the robot lost the person (2026-12-18).
    Walk from the goal toward the robot and return the first point where ``is_free``
    holds, else the first point whose cell is inside, keeping the goal's yaw.  Walking
    from the goal side keeps a shelf between the robot and the person from cutting the
    goal short: the planner routes around it.  If no such point lies on the segment,
    the goal is returned unchanged.  Returns ``(goal, moved)``.
    """
    gx, gy, gyaw = goal
    if not is_outside(gx, gy):
        return (goal, False)
    rx, ry = robot_xy
    dx, dy = rx - gx, ry - gy
    span = math.hypot(dx, dy)
    if span < 1e-9 or step <= 0.0:
        return (goal, False)
    ux, uy = dx / span, dy / span
    walked = step
    inside = None
    while walked < span:
        cx, cy = gx + ux * walked, gy + uy * walked
        if is_free(cx, cy):
            return ((cx, cy, gyaw), True)
        if inside is None and not is_outside(cx, cy):
            inside = (cx, cy, gyaw)
        walked += step
    if inside is not None:
        return (inside, True)
    return (goal, False)
    rx, ry = robot_xy
    dx, dy = rx - gx, ry - gy
    span = math.hypot(dx, dy)
    if span < 1e-9 or step <= 0.0:
        return (goal, False)
    ux, uy = dx / span, dy / span
    walked = step
    while walked < span:
        cx, cy = gx + ux * walked, gy + uy * walked
        if is_free(cx, cy):
            return ((cx, cy, gyaw), True)
        walked += step
    return (goal, False)


def snap_goal_to_nearby_free(
    goal: Tuple[float, float, float],
    is_outside: Callable[[float, float], bool],
    is_free: Callable[[float, float], bool],
    radius_m: float,
    step: float = 0.05,
) -> Tuple[Tuple[float, float, float], bool]:
    """Move a goal whose cell is outside the room to the nearest free point within ``radius_m``.

    N24-99d-f7-v: in a narrow neck (about 0.5 m wide) an estimate a few centimetres off lands
    on a wall cell, and ``pull_goal_toward_robot`` then walked the robot-goal line back to
    the first free point, 1.3 m short of the person (5 of 24 pulls on 2026-12-18).  Look
    around the goal first: candidates on a ``step`` grid inside ``radius_m`` are tried from
    the nearest outward (ties broken by angle, so the result is deterministic) and the first
    one where ``is_free`` holds wins, keeping the goal's yaw.  A goal whose own cell is
    inside, or with no free point in reach, is returned unchanged.  ``radius_m <= 0`` turns
    this off.  Returns ``(goal, moved)``.
    """
    gx, gy, gyaw = goal
    if radius_m <= 0.0 or step <= 0.0 or not is_outside(gx, gy):
        return (goal, False)
    n = int(radius_m / step)
    cands = []
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            d = math.hypot(i * step, j * step)
            if 0.0 < d <= radius_m + 1e-9:
                cands.append((d, math.atan2(j, i), i * step, j * step))
    cands.sort()
    for _, _, ox, oy in cands:
        if is_free(gx + ox, gy + oy):
            return ((gx + ox, gy + oy, gyaw), True)
    return (goal, False)


class RepeatedGoalLogGate:
    """Tell whether a goal is new enough to be logged again (N24-99d-f7-w).

    Tier1 re-evaluates the same predicted goal every tick; the pull-back log then repeated
    about every 2 s (12 lines from 2 scenes, 2026-12-18) although nothing changed.  Only the
    logging is gated: callers keep computing the goal each tick so the motion is unchanged.
    """

    def __init__(self, tol_m: float = 0.05) -> None:
        """``tol_m``: goals closer than this to the last logged one count as the same."""
        self._tol = float(tol_m)
        self._last: Optional[Tuple[float, float]] = None

    def should_log(self, x: float, y: float) -> bool:
        """Return True for the first sighting of a goal, False while it stays the same."""
        if self._last is not None and math.hypot(
                x - self._last[0], y - self._last[1]) < self._tol:
            return False
        self._last = (x, y)
        return True

    def reset(self) -> None:
        """Forget the last goal (the next one is logged)."""
        self._last = None


class TargetTrail:
    """Time-bounded trail of measured target positions, independent of any policy.

    One instance is shared by whoever needs the trail (the recovery rules, a
    learned policy, displays, data logging).  It holds no decision state.
    """

    def __init__(self, buffer_sec: float = 5.0, min_breadcrumb_dist: float = 0.15) -> None:
        """Keep ``buffer_sec`` seconds of trail; add a point after ``min_breadcrumb_dist`` m."""
        self.buffer_sec = buffer_sec
        self.min_breadcrumb_dist = min_breadcrumb_dist
        self.crumbs: Deque[Tuple[float, float, float]] = deque()

    def record(self, now: float, x: float, y: float) -> None:
        """Record a measured position (adds only if far enough from the last crumb)."""
        if self.crumbs:
            _, lx, ly = self.crumbs[-1]
            if math.hypot(x - lx, y - ly) < self.min_breadcrumb_dist:
                self.prune()
                return
        self.crumbs.append((now, x, y))
        self.prune()

    def prune(self) -> None:
        """Drop crumbs older than ``buffer_sec`` *relative to the newest crumb*.

        The newest crumb's time is the last sighting, so the trail freezes while
        the target is lost (see the module docstring).
        """
        if not self.crumbs:
            return
        cutoff = self.crumbs[-1][0] - self.buffer_sec
        while self.crumbs and self.crumbs[0][0] < cutoff:
            self.crumbs.popleft()

    def clear(self) -> None:
        """Forget the whole trail."""
        self.crumbs.clear()

    def count(self) -> int:
        """Return the number of crumbs held."""
        return len(self.crumbs)

    def points(self) -> List[Tuple[float, float]]:
        """Return the crumbs as ``(x, y)``, oldest first."""
        return [(x, y) for (_, x, y) in self.crumbs]

    def last_seen(self) -> Optional[Tuple[float, float]]:
        """Return the last *measured* position (not a prediction), or None."""
        if not self.crumbs:
            return None
        _, x, y = self.crumbs[-1]
        return (x, y)

    def goal_behind_target(self, standoff: float) -> Optional[Tuple[float, float, float]]:
        """Return ``(x, y, yaw)`` on the trail ``standoff`` metres behind the target.

        Walks back along the trail from the newest crumb accumulating segment
        length and interpolates; yaw is the walking direction.  Returns None if
        the trail has fewer than two crumbs or is shorter than ``standoff``
        (the caller then aims at the target directly).
        """
        if standoff <= 0.0 or len(self.crumbs) < 2:
            return None
        pts = self.points()
        acc = 0.0
        for i in range(len(pts) - 1, 0, -1):
            nx, ny = pts[i]
            px, py = pts[i - 1]
            seg = math.hypot(nx - px, ny - py)
            if seg < 1e-9:
                continue
            if acc + seg >= standoff:
                ratio = (standoff - acc) / seg
                gx = nx + (px - nx) * ratio
                gy = ny + (py - ny) * ratio
                yaw = math.atan2(ny - gy, nx - gx)
                return (gx, gy, yaw)
            acc += seg
        return None
