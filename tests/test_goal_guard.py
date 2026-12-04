"""Regression for the returned A1 log's second wait near the goal (52.6 s)."""
import unittest
import numpy as np
from dynamic_control import RangeWaitGuard, remaining_route_distance


class GoalGuardTests(unittest.TestCase):
    def test_returned_wall_range_does_not_block_short_final_route(self):
        # Exact range from the user log; remaining length is the estimated
        # near-goal route, not simulator truth or an obstacle label.
        recorded_range=1.0968177832892725
        original=RangeWaitGuard()
        self.assertEqual(original.update(52.6,[0.],[recorded_range])[0],"WAIT_OBSTACLE")
        fixed=RangeWaitGuard()
        self.assertIsNone(fixed.update(52.6,[0.],[recorded_range],.233)[0])
        self.assertFalse(fixed.waiting)
        self.assertAlmostEqual(fixed.effective_stop_range,.673)

    def test_crossing_far_from_goal_keeps_original_guard(self):
        guard=RangeWaitGuard()
        self.assertEqual(guard.update(9.3,[0.],[.9971115303460371],3.52)[0],"WAIT_OBSTACLE")
        self.assertEqual(guard.effective_stop_range,1.1)
        self.assertEqual(guard.effective_release_range,1.35)

    def test_close_obstacle_still_stops_at_goal(self):
        guard=RangeWaitGuard()
        self.assertEqual(guard.update(0.,[0.],[.55],0.)[0],"WAIT_OBSTACLE")
        self.assertEqual(guard.effective_stop_range,.56)

    def test_existing_wait_requires_continuous_clearance_before_release(self):
        guard=RangeWaitGuard()
        guard.update(0.,[0.],[1.09])
        self.assertIsNone(guard.update(.1,[0.],[1.09],.23)[0])
        self.assertIsNone(guard.update(1.,[0.],[1.09],.23)[0])
        self.assertEqual(guard.update(1.1,[0.],[1.09],.23)[0],"RESUME")

    def test_detour_uses_route_length_instead_of_direct_goal_distance(self):
        xy=np.array([1.9,0.])
        path=np.array([xy,[1.9,1.],[2.25,0.]])
        remaining=remaining_route_distance(path,xy,1,np.array([2.25,0.]))
        self.assertGreater(remaining,2.)
        guard=RangeWaitGuard()
        self.assertEqual(guard.update(0.,[0.],[.9],remaining)[0],"WAIT_OBSTACLE")
        self.assertEqual(guard.effective_stop_range,1.1)

    def test_missing_plan_fails_back_to_nominal_guard(self):
        xy=np.array([2.,0.])
        remaining=remaining_route_distance([xy,xy],xy,goal=[2.25,0.])
        self.assertIsNone(remaining)
        guard=RangeWaitGuard()
        self.assertEqual(guard.update(0.,[0.],[.9],remaining)[0],"WAIT_OBSTACLE")
        for invalid in (-1.,float("nan"),float("inf")):
            with self.assertRaises(ValueError):
                guard.update(0.,[0.],[.9],invalid)

    def test_hard_stop_floor_and_release_hysteresis_are_preserved(self):
        guard=RangeWaitGuard()
        for remaining in (0.,.01,.1,.2,.5,1.,5.):
            guard.update(0.,[0.],[4.],remaining)
            self.assertGreaterEqual(guard.effective_stop_range,.56)
            self.assertGreater(guard.effective_release_range,guard.effective_stop_range)

    def test_invalid_bearing_cannot_release_near_goal(self):
        guard=RangeWaitGuard()
        guard.update(0.,[0.],[.5],.1)
        for stamp in (1.,2.,3.):
            guard.update(stamp,[float("nan")],[4.],.1)
        self.assertTrue(guard.waiting)


if __name__=="__main__":
    unittest.main()
