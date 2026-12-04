"""Algorithm checks: real map/planner/SLAM with deterministic synthetic ranges.

These tests use an analytic 2D range sensor and a kinematic body. They validate
navigation logic, not the neural gait or MuJoCo's contact dynamics.
"""
import math
import unittest
import numpy as np

from navigation import OccupancyMap, follow_path, forward_obstacle_distance
from slam import LidarSLAM

BOUNDS = (-3.2, 3.2, -2.2, 2.2)


def analytic_scan(pose, obstacle_y=0., no_obstacle=False, count=240):
    bearings = np.linspace(-np.pi, np.pi, count, endpoint=False)
    ranges = np.full(count, 6.)
    boxes = [(-3.26, -3.2, -2.26, 2.26), (3.2, 3.26, -2.26, 2.26),
             (-3.26, 3.26, -2.26, -2.2), (-3.26, 3.26, 2.2, 2.26)]
    if not no_obstacle:
        boxes.append((-.42, .42, obstacle_y-.48, obstacle_y+.48))
    for i, bearing in enumerate(bearings):
        direction = np.array([math.cos(pose[2]+bearing), math.sin(pose[2]+bearing)])
        for xmin, xmax, ymin, ymax in boxes:
            near, far = -math.inf, math.inf
            for pos, d, low, high in zip(pose[:2], direction, (xmin, ymin), (xmax, ymax)):
                if abs(d) < 1e-10:
                    if not low <= pos <= high:
                        near, far = math.inf, -math.inf
                        break
                else:
                    a, b = (low-pos)/d, (high-pos)/d
                    near, far = max(near, min(a, b)), min(far, max(a, b))
            if far >= max(near, 0.) and near > .001:
                ranges[i] = min(ranges[i], near)
    return bearings, ranges


def navigation_trial(obstacle_y=0., no_obstacle=False):
    truth = np.array([-2.25, 0., 0.])
    goal = np.array([2.25, 0.])
    slam = LidarSLAM(truth[:2], BOUNDS)
    path = np.array([truth[:2], truth[:2]])
    trail = [truth[:2].copy()]
    min_clearance = math.inf
    replans = 0
    for step in range(6500):
        if step % 10 == 0:
            bearings, ranges = analytic_scan(truth, obstacle_y, no_obstacle)
            slam.update(bearings, ranges, 6.)
        if np.linalg.norm(slam.pose[:2]-goal) < .20:
            return dict(success=np.linalg.norm(truth[:2]-goal) < .25, steps=step,
                        clearance=min_clearance, trail=np.array(trail),
                        slam=slam, replans=replans)
        if step % 30 == 0:
            plan = slam.map.plan(slam.pose[:2], goal)
            path = plan.points if plan else np.array([slam.pose[:2], slam.pose[:2]])
            replans += 1
        command, _ = follow_path(path, slam.pose[:2], slam.pose[2])
        if forward_obstacle_distance(bearings, ranges) < .56:
            command[0] = 0.
        delta = .02*command[0]*np.array([math.cos(truth[2]), math.sin(truth[2])])
        truth[:2] += delta
        truth[2] += .02*command[2]
        slam.predict([.02*command[0]*1.015, 0.], .02*command[2]*1.008+.0007*.02)
        trail.append(truth[:2].copy())
        if not no_obstacle:
            outside = np.maximum(np.abs(truth[:2]-[0., obstacle_y])-[.42, .48], 0.)
            min_clearance = min(min_clearance, float(np.linalg.norm(outside))-.32)
            if min_clearance < 0:
                return dict(success=False, steps=step, clearance=min_clearance, trail=np.array(trail))
    return dict(success=False, steps=6500, clearance=min_clearance, trail=np.array(trail))


class NavigationTests(unittest.TestCase):
    def test_diagonal_corner_cut_is_rejected(self):
        walkable = np.ones((4, 4), dtype=bool)
        walkable[1, 2] = False
        self.assertFalse(OccupancyMap.line_clear((1, 1), (2, 2), walkable))

    def test_inflation_rejects_goal_inside_obstacle(self):
        grid = OccupancyMap(BOUNDS)
        grid.evidence[tuple(grid.cell([0., 0.]))] = 10
        self.assertIsNone(grid.plan(np.array([-2., 0.]), np.array([0., 0.])))

    def test_sensor_only_map_contains_obstacle(self):
        grid = OccupancyMap(BOUNDS)
        pose = np.array([-2.25, 0., 0.])
        bearings, ranges = analytic_scan(pose)
        grid.integrate(pose, bearings, ranges, 6.)
        plan = grid.plan(pose[:2], np.array([2.25, 0.]))
        self.assertIsNotNone(plan)
        self.assertGreater(np.max(np.abs(plan.points[:, 1])), .65)
        self.assertTrue((grid.evidence >= 3).any())

    def test_front_guard_ignores_side_wall(self):
        bearings = np.array([0., math.pi/2, -math.pi/2])
        self.assertAlmostEqual(forward_obstacle_distance(bearings, np.array([2., .2, .2])), 2.)

    def test_outside_goal_is_rejected(self):
        grid = OccupancyMap(BOUNDS)
        self.assertIsNone(grid.plan(np.array([-2., 0.]), np.array([100., 0.])))

    def test_slam_prediction_is_body_frame(self):
        slam = LidarSLAM([1., 2.], BOUNDS)
        slam.pose[2] = math.pi/2
        slam.predict([.5, 0.], 0.)
        np.testing.assert_allclose(slam.pose[:2], [1., 2.5], atol=1e-8)

    def test_closed_loop_centered_obstacle(self):
        result = navigation_trial()
        self.assertTrue(result["success"], result)
        self.assertGreater(result["clearance"], .03)
        self.assertGreater(np.max(np.abs(result["trail"][:, 1])), .7)
        self.assertGreater(result["slam"].match_count, 0)

    def test_shifted_obstacles_change_route(self):
        upper = navigation_trial(.45)
        lower = navigation_trial(-.45)
        self.assertTrue(upper["success"])
        self.assertTrue(lower["success"])
        # The selected side must change with the sensed obstacle placement.
        ui = np.argmin(np.abs(upper["trail"][:, 0]))
        li = np.argmin(np.abs(lower["trail"][:, 0]))
        self.assertLess(upper["trail"][ui, 1], 0.)
        self.assertGreater(lower["trail"][li, 1], 0.)

    def test_empty_scene_goes_nearly_straight(self):
        result = navigation_trial(no_obstacle=True)
        self.assertTrue(result["success"])
        self.assertLess(np.max(np.abs(result["trail"][:, 1])), .25)


if __name__ == "__main__":
    unittest.main()
