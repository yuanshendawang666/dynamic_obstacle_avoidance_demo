"""Sensor-only stop/wait/resume logic and deterministic scene motion.

CrossingMotion belongs to simulation/evaluation, never the navigation controller.
"""
from dataclasses import asdict, dataclass
import math
import numpy as np


@dataclass(frozen=True)
class CrossingMotion:
    x: float = 0.
    start_y: float = 1.4
    speed: float = .30
    start_time: float = 8.
    hold_seconds: float = 8.
    half_x: float = .30
    half_y: float = .30
    half_z: float = .40

    def __post_init__(self):
        values = tuple(asdict(self).values())
        if not all(math.isfinite(v) for v in values):
            raise ValueError("Motion parameters must be finite.")
        if self.speed <= 0 or self.start_time < 0 or self.hold_seconds < 0:
            raise ValueError("Invalid motion timing.")
        if abs(self.start_y) < 1. or abs(self.start_y)+self.half_y >= 2.2:
            raise ValueError("Crossing must start outside the travel lane and inside the room.")
        if not all(0 < v <= .5 for v in (self.half_x, self.half_y, self.half_z)):
            raise ValueError("Invalid obstacle half sizes.")

    def position(self, stamp):
        elapsed = max(0., stamp-self.start_time)
        travel = abs(self.start_y)/self.speed
        sign = 1. if self.start_y > 0 else -1.
        if elapsed < travel:
            y = self.start_y-sign*self.speed*elapsed
        elif elapsed < travel+self.hold_seconds:
            y = 0.
        else:
            y = -sign*min(abs(self.start_y), self.speed*(elapsed-travel-self.hold_seconds))
        return np.array([self.x, y, self.half_z])

    def config(self):
        return asdict(self)


def remaining_route_distance(path, xy, waypoint_index=1, goal=None):
    """Estimated remaining polyline length, or None without a valid goal route.

    Includes detours, rather than only straight-line distance to the goal.
    No map truth, obstacle labels or motion schedule is used.
    """
    path, xy = np.asarray(path), np.asarray(xy)
    if (path.ndim != 2 or path.shape[1] != 2 or len(path) < 2 or
            not np.isfinite(path).all() or not np.isfinite(xy).all()):
        return None
    if goal is not None and not np.allclose(path[-1], goal, atol=1e-6):
        return None
    index = min(max(1, waypoint_index), len(path)-1)
    return float(np.linalg.norm(path[index]-xy)+
                 np.linalg.norm(np.diff(path[index:],axis=0),axis=1).sum())


class RangeWaitGuard:
    """Sensor guard with a bounded remaining-route horizon; no world truth.

    A wall beyond the requested stopping destination need not block arrival.
    Always retain the hard 0.56 m stop and the robot-footprint margin.
    """
    def __init__(self, stop_range=1.10, release_range=1.35,
                 half_width=.65, clear_seconds=1.0,
                 minimum_stop_range=.56, body_margin=.44):
        if not (all(math.isfinite(v) for v in (stop_range, release_range, half_width,
                                               clear_seconds, minimum_stop_range, body_margin))
                and .56 <= minimum_stop_range <= stop_range < release_range
                and half_width > 0 and clear_seconds > 0 and body_margin >= .44):
            raise ValueError("Invalid range guard thresholds.")
        self.stop_range, self.release_range = stop_range, release_range
        self.half_width, self.clear_seconds = half_width, clear_seconds
        self.minimum_stop_range = minimum_stop_range
        self.body_margin = body_margin
        self.effective_stop_range = stop_range
        self.effective_release_range = release_range
        self.waiting = False
        self.clear_since = None
        self.wait_since = None
        self.wait_count = 0
        self.resume_count = 0
        self.total_wait_seconds = 0.
        self.intervals = []

    def update(self, stamp, bearings, ranges, remaining_distance=None):
        stop, release = self.stop_range, self.release_range
        if remaining_distance is not None:
            if not math.isfinite(remaining_distance) or remaining_distance < 0:
                raise ValueError("Remaining route length must be finite and nonnegative.")
            horizon = max(self.minimum_stop_range, remaining_distance+self.body_margin)
            stop = min(stop, horizon)
            release = min(release, horizon+self.release_range-self.stop_range)
        self.effective_stop_range, self.effective_release_range = stop, release
        bearings, ranges = np.asarray(bearings), np.asarray(ranges)
        if bearings.shape != ranges.shape or ranges.size == 0:
            raise ValueError("Nonempty, matching scan arrays required.")
        valid = np.isfinite(ranges) & np.isfinite(bearings) & (ranges > 0)
        x, y = ranges*np.cos(bearings), ranges*np.sin(bearings)
        corridor = valid & (x > .01) & (np.abs(y) <= self.half_width)
        # Missing/invalid readings fail closed instead of releasing a stopped robot.
        nearest = float(x[corridor].min()) if corridor.any() else math.inf
        if not valid.all():
            nearest = 0.
        transition = None
        if not self.waiting and nearest < stop:
            self.waiting = True
            self.wait_since = stamp
            self.wait_count += 1
            transition = "WAIT_OBSTACLE"
        if self.waiting:
            if nearest >= release:
                if self.clear_since is None:
                    self.clear_since = stamp
                if stamp-self.clear_since >= self.clear_seconds-1e-9:
                    duration = stamp-self.wait_since
                    self.total_wait_seconds += duration
                    self.intervals.append(dict(start_s=self.wait_since, end_s=stamp, duration_s=duration))
                    self.waiting = False
                    self.clear_since = self.wait_since = None
                    self.resume_count += 1
                    transition = "RESUME"
            else:
                self.clear_since = None
        return transition, nearest

    def wait_seconds(self, now):
        return self.total_wait_seconds+(now-self.wait_since if self.waiting else 0.)


class PersistentHitFilter:
    """Confirm endpoints from repeated range scans, without semantic labels.

    Moving endpoints remain in the immediate range guard but are not instantly
    made permanent map obstacles. Recently vanished cells are forgotten.
    """
    def __init__(self, cell_size=.16, confirmation_seconds=2., max_gap=.25):
        self.cell_size = cell_size
        self.confirmation_seconds = confirmation_seconds
        self.max_gap = max_gap
        self.seen = {}

    def update(self, stamp, pose, bearings, ranges, max_range):
        pose = np.asarray(pose)
        bearings, ranges = np.asarray(bearings), np.asarray(ranges)
        valid = np.isfinite(ranges) & (ranges > .05) & (ranges < max_range-.002)
        indices = np.flatnonzero(valid)
        directions = bearings[indices]+pose[2]
        endpoints = pose[:2]+ranges[indices,None]*np.c_[np.cos(directions),np.sin(directions)]
        cells = np.rint(endpoints/self.cell_size).astype(int)
        current = set(map(tuple,cells))
        self.seen = {cell: history for cell,history in self.seen.items()
                     if stamp-history[1] <= self.max_gap+1e-9}
        for cell in current:
            previous = self.seen.get(cell)
            first = previous[0] if previous else stamp
            self.seen[cell] = (first,stamp)
        mask = np.zeros(len(ranges),dtype=bool)
        for index,cell in zip(indices,map(tuple,cells)):
            mask[index] = stamp-self.seen[cell][0] >= self.confirmation_seconds-1e-9
        return mask


def planar_base_clearance(robot_xy, obstacle_xyz, motion, base_radius=.44):
    """Offline proxy: base-circle to obstacle footprint, not exact mesh clearance."""
    outside = np.maximum(np.abs(np.asarray(robot_xy)-obstacle_xyz[:2])-
                         [motion.half_x,motion.half_y],0.)
    return float(np.linalg.norm(outside)-base_radius)
