"""Lightweight 2D SLAM: noisy proprioceptive odometry + local scan matching.

No absolute simulator pose is accepted after initialization. This is a small
static-room baseline, not a replacement for a production SLAM with loop closure.
"""
from __future__ import annotations

import math
import numpy as np
from scipy.ndimage import distance_transform_edt

from navigation import OccupancyMap, wrap_angle


def rotation(yaw):
    return np.array([[math.cos(yaw), -math.sin(yaw)],
                     [math.sin(yaw), math.cos(yaw)]])


class LidarSLAM:
    def __init__(self, start_xy, bounds, resolution=.08, clearance=.52):
        self.pose = np.r_[start_xy, 0.].astype(float)
        self.odometry = self.pose.copy()
        self.map = OccupancyMap(bounds, resolution, clearance)
        self.match_count = 0
        self.corrected_scans = 0
        self.last_match_residual = None

    def predict(self, local_delta, yaw_delta):
        for pose in (self.pose, self.odometry):
            pose[:2] += rotation(pose[2]+.5*yaw_delta) @ np.asarray(local_delta)
            pose[2] = wrap_angle(pose[2]+yaw_delta)

    def update(self, bearings, distances, max_range, stable_hits=None):
        hit = (distances > .05) & (distances < max_range-.002) & np.isfinite(distances)
        if stable_hits is not None:
            hit &= np.asarray(stable_hits, dtype=bool)
        if self.map.scan_count >= 3 and hit.sum() >= 16 and np.count_nonzero(self.map.evidence >= 3) >= 10:
            vectors = np.c_[np.cos(bearings[hit]), np.sin(bearings[hit])]
            endpoints = (vectors*distances[hit, None])[::2]
            field = distance_transform_edt(self.map.evidence < 3)*self.map.resolution
            prior = self.pose.copy()
            shifts = np.array([(x, y) for x in (-.06, -.03, 0., .03, .06)
                               for y in (-.06, -.03, 0., .03, .06)])
            best_cost, best = math.inf, prior
            for dyaw in (0., -.0175, .0175, -.035, .035):
                world = endpoints @ rotation(prior[2]+dyaw).T + prior[:2]
                cells = self.map.cell(world[None, :, :] + shifts[:, None, :])
                inside = self.map.inside(cells)
                row = cells[..., 0].clip(0, field.shape[0]-1)
                col = cells[..., 1].clip(0, field.shape[1]-1)
                residual = np.where(inside, np.minimum(field[row, col], .25), .25)
                residual = np.sort(residual, axis=1)[:, :max(8, int(.85*len(endpoints)))]
                scores = residual.mean(axis=1)+.15*np.linalg.norm(shifts, axis=1)+.10*abs(dyaw)
                i = int(np.argmin(scores))
                if scores[i] < best_cost-1e-10:
                    best_cost = float(scores[i])
                    best = prior+np.r_[shifts[i], dyaw]
            # Small blended corrections avoid abrupt grid-sized pose jumps.
            correction = best-prior
            self.pose[:] = prior+.65*correction
            self.pose[2] = wrap_angle(self.pose[2])
            self.match_count += 1
            self.corrected_scans += int(np.linalg.norm(correction) > 1e-7)
            self.last_match_residual = best_cost
        self.map.integrate(self.pose, bearings, distances, max_range, stable_hits)
