"""Sensor/state/mapping tests. Analytic motion is a surrogate, not A1 validation."""
import math
import unittest
import numpy as np
from dynamic_control import CrossingMotion, PersistentHitFilter, RangeWaitGuard
from navigation import OccupancyMap, follow_path, forward_obstacle_distance
from slam import LidarSLAM
from test_navigation import analytic_scan


def crossing_scan(pose, position, motion):
    bearings,ranges=analytic_scan(pose,no_obstacle=True)
    for i,bearing in enumerate(bearings):
        direction=np.array([math.cos(pose[2]+bearing), math.sin(pose[2]+bearing)])
        low=position[:2]-[motion.half_x,motion.half_y]
        high=position[:2]+[motion.half_x,motion.half_y]
        near,far=-math.inf,math.inf
        for origin,d,a,b in zip(pose[:2],direction,low,high):
            if abs(d)<1e-10:
                if not a<=origin<=b:
                    near,far=math.inf,-math.inf
                    break
            else:
                intersections=sorted(((a-origin)/d,(b-origin)/d))
                near,far=max(near,intersections[0]),min(far,intersections[1])
        if far>=max(near,0.) and near>.001:
            ranges[i]=min(ranges[i],near)
    return bearings,ranges


class DynamicTests(unittest.TestCase):
    def test_motion_continuity_hold_and_opposite_directions(self):
        left=CrossingMotion()
        right=CrossingMotion(start_y=-1.4)
        center=left.start_time+1.4/left.speed
        self.assertAlmostEqual(left.position(center)[1],0.)
        self.assertAlmostEqual(left.position(center+left.hold_seconds)[1],0.)
        for t in np.linspace(0,40,201):
            self.assertAlmostEqual(left.position(t)[1],-right.position(t)[1])
        positions=np.array([left.position(t)[1] for t in np.arange(0,40,.02)])
        self.assertLessEqual(np.abs(np.diff(positions)).max(),left.speed*.02+1e-9)

    def test_wait_hysteresis_requires_continuous_clearance(self):
        g=RangeWaitGuard()
        self.assertEqual(g.update(0.,[0.],[.9])[0],"WAIT_OBSTACLE")
        self.assertIsNone(g.update(.1,[0.],[1.2])[0])
        g.update(.2,[0.],[2.])
        g.update(.9,[0.],[1.2])
        g.update(1.,[0.],[2.])
        self.assertIsNone(g.update(1.9,[0.],[2.])[0])
        self.assertEqual(g.update(2.,[0.],[2.])[0],"RESUME")
        self.assertEqual(g.resume_count,1)
        self.assertAlmostEqual(g.wait_seconds(10.),2.)

    def test_side_and_rear_objects_do_not_stop(self):
        g=RangeWaitGuard()
        g.update(0.,[math.pi/2,math.pi,0.],[.2,.2,4.])
        self.assertFalse(g.waiting)

    def test_invalid_scan_cannot_release(self):
        g=RangeWaitGuard()
        g.update(0.,[0.],[.9])
        for t in range(1,5):
            g.update(float(t),[0.],[float("nan")])
        self.assertTrue(g.waiting)
        self.assertEqual(g.resume_count,0)

    def test_transient_returns_still_stop_without_becoming_occupied(self):
        f=PersistentHitFilter()
        g=RangeWaitGuard()
        mask=f.update(0.,[0.,0.,0.],[0.],[.8],6.)
        grid=OccupancyMap()
        grid.integrate([0.,0.,0.],[0.],[.8],6.,mask)
        self.assertFalse((grid.evidence>=3).any())
        g.update(0.,[0.],[.8])
        self.assertTrue(g.waiting)

    def test_persistent_hits_and_gap_reset(self):
        f=PersistentHitFilter()
        for t in np.arange(0,2.1,.1):
            mask=f.update(float(t),[0.,0.,0.],[0.],[1.],6.)
        self.assertTrue(mask[0])
        self.assertFalse(f.update(3.,[0.,0.,0.],[0.],[1.],6.)[0])

    def test_departed_obstacle_is_cleared_by_visible_free_space(self):
        grid=OccupancyMap()
        for _ in range(10):
            grid.integrate([0.,0.,0.],[0.],[.8],6.)
        self.assertTrue((grid.evidence>=3).any())
        for _ in range(15):
            grid.integrate([0.,0.,0.],[0.],[3.],6.,[False])
        self.assertFalse((grid.evidence>=3).any())

    def test_closed_loop_wait_resume_both_directions(self):
        for start_y in (1.4,-1.4):
            with self.subTest(start_y=start_y):
                motion=CrossingMotion(start_y=start_y)
                pose=np.array([-2.25,0.,0.])
                slam=LidarSLAM(pose[:2],(-3.2,3.2,-2.2,2.2),clearance=.6)
                guard,filter_=RangeWaitGuard(),PersistentHitFilter()
                path=np.array([pose[:2],pose[:2]])
                index=1
                for step in range(4500):
                    t=step*.02
                    if step%5==0:
                        bearings,ranges=crossing_scan(pose,motion.position(t),motion)
                        mask=filter_.update(t,slam.pose,bearings,ranges,6.)
                        slam.update(bearings,ranges,6.,mask)
                        transition,_=guard.update(t,bearings,ranges)
                    if np.linalg.norm(pose[:2]-[2.25,0.])<=.20:
                        break
                    command=np.zeros(3)
                    if t>=1.2 and not guard.waiting:
                        if step%30==0:
                            plan=slam.map.plan(slam.pose[:2],np.array([2.25,0.]))
                            path=plan.points if plan else np.array([slam.pose[:2],slam.pose[:2]])
                            index=1
                        command,index=follow_path(path,slam.pose[:2],slam.pose[2],.26,index)
                        if forward_obstacle_distance(bearings,ranges)<.56:
                            command[0]=0.
                    # Translational gain roughly reflects slower-than-command gait,
                    # but is deliberately not presented as a calibrated A1 model.
                    local=.02*command[0]*.5
                    pose[:2]+=local*np.array([math.cos(pose[2]),math.sin(pose[2])])
                    pose[2]+=.02*command[2]
                    slam.predict([local,0.],.02*command[2])
                self.assertLessEqual(np.linalg.norm(pose[:2]-[2.25,0.]),.20)
                self.assertGreaterEqual(guard.wait_count,1)
                self.assertGreaterEqual(guard.resume_count,1)
                self.assertGreater(guard.wait_seconds(t),2.)


if __name__=="__main__":
    unittest.main()
