"""Regressions from static_suite_v1: recorded plans, not claimed physical validation."""
import json
import math
from pathlib import Path
import unittest
import numpy as np
from navigation import follow_path, wrap_angle


FIXTURES=json.loads((Path(__file__).parent/"fixtures/static_stalls_v1.json").read_text())


def old_follow(path,xy,yaw,max_speed):
    index=1
    while index<len(path)-1 and np.linalg.norm(path[index]-xy)<.11:
        index+=1
    delta=path[index]-xy
    error=wrap_angle(math.atan2(delta[1],delta[0])-yaw)
    v=min(max_speed,.85*np.linalg.norm(delta))*max(0.,math.cos(error))
    return np.array([0. if abs(error)>.55 else v,0.,np.clip(1.5*error,-.6,.6)]),index


def advance(pose,command):
    # Regression surrogate only: the benchmark shows nearly no translation
    # at 0.10..0.13 m/s. Model a 0.16 m/s dead zone, not A1 dynamics.
    velocity=command[0] if command[0]>=.16 else 0.
    pose[:2]+=.02*velocity*np.array([math.cos(pose[2]),math.sin(pose[2])])
    pose[2]=wrap_angle(pose[2]+.02*command[2])


class TrackingRegressionTests(unittest.TestCase):
    def test_recorded_left_navigation_stalls_with_old_tracker(self):
        f=next(f for f in FIXTURES if f["case"]=="left" and f["seed"]==19)
        path=np.array(f["plan"]["xy"])
        for tracker,expected in [(old_follow,False),(follow_path,True)]:
            pose=np.array(f["pose"])
            reached=False
            index=1
            for _ in range(2500):
                if np.linalg.norm(pose[:2]-path[-1])<=.20:
                    reached=True
                    break
                if tracker is follow_path:
                    command,index=tracker(path,pose[:2],pose[2],.26,index)
                else:
                    command,index=tracker(path,pose[:2],pose[2],.26)
                advance(pose,command)
            self.assertEqual(reached,expected)

    def test_all_recorded_recovery_paths_complete_in_deadzone_surrogate(self):
        for f in FIXTURES:
            if f["plan"]["mode"]!="recover_clearance":
                continue
            with self.subTest(case=f["case"]):
                path=np.array(f["plan"]["xy"])
                pose=np.array(f["pose"])
                index=1
                for _ in range(3500):
                    if np.linalg.norm(pose[:2]-path[-1])<=.20:
                        break
                    command,index=follow_path(path,pose[:2],pose[2],.22,index)
                    advance(pose,command)
                self.assertLessEqual(np.linalg.norm(pose[:2]-path[-1]),.20)

    def test_short_escape_waypoint_is_not_skipped(self):
        f=next(f for f in FIXTURES if f["case"]=="left" and f["seed"]==7)
        path=np.array(f["plan"]["xy"])
        pose=np.array(f["pose"])
        self.assertLess(np.linalg.norm(path[1]-pose[:2]),.11)
        _,old_index=old_follow(path,pose[:2],pose[2],.10)
        command,new_index=follow_path(path,pose[:2],pose[2],.22)
        self.assertEqual(old_index,2)
        self.assertEqual(new_index,1)
        # Escape is behind the current heading: first rotate, do not drive
        # toward the later segment while still in the soft inflation margin.
        self.assertEqual(command[0],0.)

    def test_turn_and_goal_commands_remain_bounded(self):
        for angle in np.linspace(-math.pi,math.pi,101):
            command,_=follow_path(np.array([[0.,0.],[1.,0.]]),np.zeros(2),angle,.26)
            self.assertTrue(0<=command[0]<=.26)
            self.assertLessEqual(abs(command[2]),.60)
            if abs(angle)>.55:
                self.assertEqual(command[0],0.)
        command,_=follow_path(np.array([[0.,0.],[.1,0.]]),np.zeros(2),0.,.26)
        self.assertLess(command[0],.16)

if __name__=="__main__":
    unittest.main()
