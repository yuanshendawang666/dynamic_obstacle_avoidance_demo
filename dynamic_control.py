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


class RangeWaitGuard:
    """Only receives scan ranges/bearings and elapsed time; no world truth."""
    def __init__(self, stop_range=1.10, release_range=1.35,
                 half_width=.65, clear_seconds=1.0):
        if not (0 < stop_range < release_range and half_width > 0 and clear_seconds > 0):
            raise ValueError("Invalid range guard thresholds.")
        self.stop_range, self.release_range = stop_range, release_range
        self.half_width, self.clear_seconds = half_width, clear_seconds
        self.waiting = False
        self.clear_since = None
        self.wait_since = None
        self.wait_count = 0
        self.resume_count = 0
        self.total_wait_seconds = 0.
        self.intervals = []

    def update(self, stamp, bearings, ranges):
        bearings, ranges = np.asarray(bearings), np.asarray(ranges)
        if bearings.shape != ranges.shape or ranges.size == 0:
            raise ValueError("Nonempty, matching scan arrays required.")
        valid = np.isfinite(ranges) & (ranges > 0)
        x, y = ranges*np.cos(bearings), ranges*np.sin(bearings)
        corridor = valid & (x > .01) & (np.abs(y) <= self.half_width)
        # Missing/invalid readings fail closed instead of releasing a stopped robot.
        nearest = float(x[corridor].min()) if corridor.any() else math.inf
        if not valid.all():
            nearest = 0.
        transition = None
        if not self.waiting and nearest < self.stop_range:
            self.waiting = True
            self.wait_since = stamp
            self.wait_count += 1
            transition = "WAIT_OBSTACLE"
        if self.waiting:
            if nearest >= self.release_range:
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
