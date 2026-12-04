"""Regressions for the first physical run's odometry/map/planner deadlock."""
import json
import math
import unittest
from pathlib import Path
import numpy as np

from navigation import OccupancyMap
from robot import planar_increment, quaternion_yaw
from slam import LidarSLAM
from test_navigation import analytic_scan


class RecoveryTests(unittest.TestCase):
    def measured_box(self):
        grid = OccupancyMap(clearance=.60)
        rows, cols = np.indices(grid.shape)
        xy = grid.point(np.stack((rows, cols), axis=-1))
        mask = (np.abs(xy[..., 0]) <= .42) & (np.abs(xy[..., 1]) <= .48)
        grid.evidence[mask] = 24
        grid.observed[:] = True
        return grid

    def test_start_in_soft_margin_can_escape(self):
        grid = self.measured_box()
        start = np.array([-.88, .72])
        plan = grid.plan(start, np.array([2.25, 0.]))
        self.assertIsNotNone(plan, grid.last_failure)
        self.assertEqual(plan.mode, "recover_clearance")
        _, distances = grid.traversability()
        hard = (distances >= .44) & grid.observed
        # Every recovery prefix segment before the first preferred-clear point
        # must retain the same hard envelope and not clear occupied cells.
        self.assertTrue(grid.line_clear(grid.cell(plan.points[0]),
                                        grid.cell(plan.points[1]), hard))
        self.assertTrue((grid.evidence[grid.evidence >= 3] == 24).all())

    def test_start_inside_hard_envelope_is_rejected(self):
        grid = self.measured_box()
        self.assertIsNone(grid.plan(np.array([-.50, .48]), np.array([2.25, 0.])))
        self.assertEqual(grid.last_failure["reason"], "start_in_obstacle_margin_no_safe_escape")

    def test_occupied_goal_is_never_cleared_for_recovery(self):
        grid = self.measured_box()
        goal = np.array([2.25, 0.])
        grid.evidence[tuple(grid.cell(goal))] = 24
        self.assertIsNone(grid.plan(np.array([-2., 0.]), goal))
        self.assertEqual(grid.last_failure["reason"], "goal_in_obstacle_margin")
        self.assertEqual(grid.evidence[tuple(grid.cell(goal))], 24)

    def test_displacement_and_imu_turn_match_slam_midpoint_model(self):
        delta = np.array([.07, .04])
        yaw_start, yaw_end = .4, .6
        local, turn = planar_increment(delta, yaw_start, yaw_end)
        slam = LidarSLAM([0., 0.], (-3.2, 3.2, -2.2, 2.2))
        slam.pose[2] = yaw_start
        slam.predict(local, turn)
        np.testing.assert_allclose(slam.pose, [*delta, yaw_end], atol=1e-10)

    def test_imu_wraparound_has_small_positive_turn(self):
        local, turn = planar_increment([.01, 0.], 3.13, -3.13)
        self.assertGreater(turn, 0.)
        self.assertLess(turn, .03)
        self.assertTrue(np.isfinite(local).all())
        self.assertAlmostEqual(quaternion_yaw([math.cos(.3), 0., 0., math.sin(.3)]), .6)

    def test_reported_corrupted_map_has_explicit_failure_reason(self):
        root = Path(__file__).parent/"fixtures"
        fixture = np.load(root/"failed_map.npz")
        grid = OccupancyMap()
        grid.evidence[:] = fixture["evidence"]
        grid.observed[:] = fixture["observed"]
        self.assertIsNone(grid.plan(fixture["estimated_xy"], np.array([2.25, 0.])))
        self.assertEqual(grid.last_failure["reason"], "goal_in_obstacle_margin")

    def test_reference_odometry_replay_does_not_paint_goal_as_obstacle(self):
        # Reference trajectory from the first failed physical run. Finite
        # differences are an offline sensor reference, not production input.
        rows = np.loadtxt(Path(__file__).parent/"fixtures"/"failed_motion.csv", delimiter=",")
        slam = LidarSLAM(rows[0, 1:3], (-3.2, 3.2, -2.2, 2.2))
        for previous, current in zip(rows[:-1], rows[1:]):
            local, turn = planar_increment(current[1:3]-previous[1:3],
                                            previous[3], current[3])
            slam.predict(local*1.015, turn*1.008)
            bearings, ranges = analytic_scan(current[1:4])
            slam.update(bearings, ranges, 6.)
        goal = tuple(slam.map.cell([2.25, 0.]))
        self.assertLess(slam.map.evidence[goal], 3)
        self.assertLess(np.linalg.norm(slam.odometry[:2]-rows[-1, 1:3]), .10)


if __name__ == "__main__":
    unittest.main()
