"""Lidar occupancy mapping, clearance-aware A*, and local path tracking.

The planner receives only scans, the robot pose and the goal. Obstacle coordinates
belong to the simulator/evaluator and are never passed to this module.
"""
from __future__ import annotations

import heapq
import math
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import distance_transform_edt


def wrap_angle(value: float) -> float:
    return (value + math.pi) % (2 * math.pi) - math.pi


@dataclass
class Plan:
    points: np.ndarray
    length_m: float
    unknown_fraction: float
    mode: str = "navigate"


class OccupancyMap:
    def __init__(self, bounds=(-3.2, 3.2, -2.2, 2.2), resolution=0.08, clearance=0.52):
        self.bounds = tuple(float(x) for x in bounds)
        self.resolution = float(resolution)
        self.clearance = float(clearance)
        xmin, xmax, ymin, ymax = self.bounds
        self.origin = np.array([xmin, ymin])
        self.shape = (math.ceil((ymax-ymin)/resolution)+1,
                      math.ceil((xmax-xmin)/resolution)+1)
        self.evidence = np.zeros(self.shape, dtype=np.int16)
        self.observed = np.zeros(self.shape, dtype=bool)
        self.scan_count = 0
        self.last_failure = None

    def cell(self, xy):
        return np.rint((np.asarray(xy)-self.origin)/self.resolution).astype(int)[..., ::-1]

    def point(self, rc):
        return self.origin + np.asarray(rc)[..., ::-1]*self.resolution

    def inside(self, rc):
        rc = np.asarray(rc)
        return ((rc >= 0) & (rc < np.array(self.shape))).all(axis=-1)

    def integrate(self, pose, bearings, distances, max_range, hit_mask=None):
        """Ray tracing marks visible free space and occupied endpoints; no map truth."""
        pose = np.asarray(pose)
        occupied = np.zeros(self.shape, dtype=bool)
        free = np.zeros(self.shape, dtype=bool)
        for ray_index, (bearing, distance) in enumerate(zip(bearings, distances)):
            if not np.isfinite(distance) or distance <= 0:
                continue
            distance = min(float(distance), max_range)
            theta = pose[2] + bearing
            direction = np.array([math.cos(theta), math.sin(theta)])
            hit = distance < max_range - 0.002
            free_distance = max(0., distance - (1.4*self.resolution if hit else 0.))
            sample_count = max(2, math.ceil(free_distance/(self.resolution*.45))+1)
            points = pose[:2] + np.linspace(0., free_distance, sample_count)[:, None]*direction
            cells = self.cell(points)
            cells = cells[self.inside(cells)]
            free[cells[:, 0], cells[:, 1]] = True
            endpoint = self.cell(pose[:2] + distance*direction)
            if hit and self.inside(endpoint) and (hit_mask is None or hit_mask[ray_index]):
                occupied[tuple(endpoint)] = True
        self.evidence[free & ~occupied] -= 2
        self.evidence[occupied] += 6
        np.clip(self.evidence, -20, 24, out=self.evidence)
        self.observed |= free | occupied
        self.scan_count += 1

    def traversability(self):
        blocked = self.evidence >= 3
        # Bounds describe the experiment's allowed area, not obstacle locations.
        blocked = blocked.copy()
        blocked[[0, -1], :] = True
        blocked[:, [0, -1]] = True
        distance = distance_transform_edt(~blocked)*self.resolution
        return distance >= self.clearance, distance

    @staticmethod
    def line_clear(a, b, walkable):
        """Sample a segment conservatively, including diagonal corner crossings."""
        a, b = np.asarray(a), np.asarray(b)
        n = max(2, int(np.max(np.abs(b-a))*4)+1)
        cells = np.rint(np.linspace(a, b, n)).astype(int)
        if ((cells < 0) | (cells >= np.array(walkable.shape))).any():
            return False
        if not walkable[cells[:, 0], cells[:, 1]].all():
            return False
        for previous, current in zip(cells[:-1], cells[1:]):
            if (previous != current).all():
                if not (walkable[previous[0], current[1]] and
                        walkable[current[0], previous[1]]):
                    return False
        return True

    def plan(self, start_xy, goal_xy):
        self.last_failure = None
        walkable, distances = self.traversability()
        start, goal = tuple(self.cell(start_xy)), tuple(self.cell(goal_xy))
        if not self.inside(start) or not self.inside(goal):
            self.last_failure = {"reason": "start_or_goal_outside_map"}
            return None
        details = {"start_clearance_m": float(distances[start]),
                   "goal_clearance_m": float(distances[goal]),
                   "preferred_clearance_m": self.clearance}
        if not walkable[goal]:
            self.last_failure = dict(reason="goal_in_obstacle_margin", **details)
            return None
        if not walkable[start]:
            recovered = self._recovery_plan(start_xy, goal_xy, walkable, distances)
            if recovered is not None:
                return recovered
            self.last_failure = dict(reason="start_in_obstacle_margin_no_safe_escape", **details)
            return None
        queue = [(0., 0., start)]
        costs, parents = {start: 0.}, {}
        moves = ((-1, 0), (0, -1), (0, 1), (1, 0),
                 (-1, -1), (-1, 1), (1, -1), (1, 1))
        while queue:
            _, cost, current = heapq.heappop(queue)
            if cost > costs.get(current, math.inf) + 1e-9:
                continue
            if current == goal:
                break
            row, col = current
            for dr, dc in moves:
                child = row+dr, col+dc
                if not self.inside(child) or not walkable[child]:
                    continue
                if dr and dc and not (walkable[row, col+dc] and walkable[row+dr, col]):
                    continue
                unknown_penalty = 1.8 if not self.observed[child] else 0.
                clearance_penalty = .08 / max(float(distances[child]), .05)
                candidate = cost + math.hypot(dr, dc)*(1.+unknown_penalty+clearance_penalty)
                if candidate + 1e-9 < costs.get(child, math.inf):
                    costs[child], parents[child] = candidate, current
                    heuristic = math.hypot(child[0]-goal[0], child[1]-goal[1])
                    heapq.heappush(queue, (candidate+heuristic, candidate, child))
        if goal not in costs:
            self.last_failure = dict(reason="no_connected_route", **details)
            return None
        chain = [goal]
        while chain[-1] != start:
            chain.append(parents[chain[-1]])
        chain.reverse()
        # String pulling uses the same inflated map and corner-crossing checks.
        sparse, index = [chain[0]], 0
        while index < len(chain)-1:
            last = index+1
            for target in range(index+2, len(chain)):
                if not self.line_clear(chain[index], chain[target], walkable):
                    break
                last = target
            sparse.append(chain[last])
            index = last
        path = self.point(sparse).astype(float)
        path[0], path[-1] = start_xy, goal_xy
        # Recheck sub-cell start/end replacements.
        for a, b in zip(path[:-1], path[1:]):
            if not self.line_clear(self.cell(a), self.cell(b), walkable):
                self.last_failure = dict(reason="segment_validation_failed", **details)
                return None
        unknown = float(np.mean([not self.observed[rc] for rc in chain]))
        length = float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum())
        return Plan(path, length, unknown)

    def _recovery_plan(self, start_xy, goal_xy, preferred, distances):
        """Escape a soft inflation margin through observed, hard-clear cells.

        Never clear occupied cells, never relax the goal, and never accept a
        start below the hard 0.44 m envelope. This is bounded margin recovery,
        not permission to walk through obstacles or unobserved escape space.
        """
        start = tuple(self.cell(start_xy))
        hard_clearance = .44
        hard = (distances >= hard_clearance) & self.observed
        if not hard[start]:
            return None
        queue, parents, costs = [(0., start)], {}, {start: 0.}
        moves = ((-1, 0), (0, -1), (0, 1), (1, 0),
                 (-1, -1), (-1, 1), (1, -1), (1, 1))
        while queue:
            cost, current = heapq.heappop(queue)
            if cost > costs[current]+1e-9:
                continue
            if preferred[current] and current != start:
                onward = self.plan(self.point(current), goal_xy)
                if onward is not None:
                    chain = [current]
                    while chain[-1] != start:
                        chain.append(parents[chain[-1]])
                    prefix = self.point(chain[::-1]).astype(float)
                    prefix[0] = start_xy
                    # Compress the short escape corridor with the hard mask.
                    sparse, index = [prefix[0]], 0
                    while index < len(prefix)-1:
                        end = index+1
                        for candidate in range(index+2, len(prefix)):
                            if not self.line_clear(self.cell(prefix[index]),
                                                   self.cell(prefix[candidate]), hard):
                                break
                            end = candidate
                        sparse.append(prefix[end])
                        index = end
                    path = np.vstack((np.asarray(sparse), onward.points[1:]))
                    self.last_failure = None
                    return Plan(path, float(np.linalg.norm(np.diff(path, axis=0), axis=1).sum()),
                                onward.unknown_fraction, "recover_clearance")
            row, col = current
            for dr, dc in moves:
                child = row+dr, col+dc
                if not self.inside(child) or not hard[child]:
                    continue
                if dr and dc and not (hard[row, col+dc] and hard[row+dr, col]):
                    continue
                # Recovery must not enter tighter clearance than its parent.
                if distances[child]+1e-8 < distances[current]:
                    continue
                if np.linalg.norm(self.point(child)-np.asarray(start_xy)) > .8:
                    continue
                new_cost = cost+math.hypot(dr, dc)
                if new_cost < costs.get(child, math.inf):
                    costs[child], parents[child] = new_cost, current
                    heapq.heappush(queue, (new_cost, child))
        return None

    def labels(self):
        result = np.zeros(self.shape, dtype=np.uint8)
        result[self.observed] = 1
        result[self.evidence >= 3] = 2
        return result


def follow_path(path, xy, yaw, max_speed=.26, waypoint_index=1):
    """Track corners without dropping short clearance-recovery segments.

    The A1 gait stalls under small forward commands in the physical benchmark.
    Keep transit commands in its observed moving range; slow only at the final
    goal. Retain the returned index until the next replan so that passing a
    corner cannot switch the target back behind the robot. This is not permission to bypass the independent lidar stop.
    """
    if len(path) < 2:
        return np.zeros(3), 0
    index = min(max(1, waypoint_index), len(path)-1)
    while index < len(path)-1 and (np.linalg.norm(path[index]-xy) < .04 or
                                 np.dot(xy-path[index], path[index]-path[index-1]) >= 0.):
        index += 1
    delta = path[index] - xy
    distance = float(np.linalg.norm(delta))
    error = wrap_angle(math.atan2(delta[1], delta[0])-yaw)
    desired_speed = min(max_speed, .85*distance)
    if index < len(path)-1 or distance > .20:
        desired_speed = max(desired_speed, min(max_speed, .22))
    forward = desired_speed * max(0., math.cos(error))
    if abs(error) > .55:
        forward = 0.
    return np.array([forward, 0., np.clip(1.5*error, -.60, .60)]), index


def forward_obstacle_distance(bearings, distances, half_width=.30):
    """Nearest lidar endpoint in the robot's forward travel corridor."""
    x = np.cos(bearings)*distances
    y = np.sin(bearings)*distances
    valid = (x > .01) & (np.abs(y) < half_width)
    return float(x[valid].min()) if valid.any() else math.inf
