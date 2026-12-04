"""Real MuJoCo interface tests with a tiny joint fixture, without policy inference."""
import importlib.util
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET
import numpy as np
from scene import JOINTS, make_model, cast_lidar
from dynamic_control import CrossingMotion


@unittest.skipUnless(importlib.util.find_spec("mujoco"),"MuJoCo unavailable")
class DynamicPhysicsTests(unittest.TestCase):
    def fixture(self,directory):
        root=ET.Element("mujoco")
        world=ET.SubElement(root,"worldbody")
        body=ET.SubElement(world,"body",name="trunk",pos="-1 0 .4")
        ET.SubElement(body,"freejoint")
        ET.SubElement(body,"geom",type="box",size=".22 .12 .12",mass="5")
        for i,joint in enumerate(JOINTS):
            limb=ET.SubElement(body,"body",pos=f"0 0 {i*.005}")
            ET.SubElement(limb,"joint",name=joint,type="hinge",axis="0 1 0")
            ET.SubElement(limb,"geom",type="sphere",size=".01",mass=".01",contype="0",conaffinity="0")
        asset=Path(directory)/"a1.xml"
        (asset.parent/"assets").mkdir()
        asset.write_text(ET.tostring(root,encoding="unicode"))
        return asset

    def test_moving_geom_is_seen_by_real_lidar_and_restored_in_replay(self):
        import mujoco
        with tempfile.TemporaryDirectory() as directory:
            model=make_model(self.fixture(directory),no_obstacle=True,
                             moving_obstacle=CrossingMotion().config())
            data=mujoco.MjData(model)
            mocap=int(model.body_mocapid[model.body("crossing_body").id])
            mujoco.mj_forward(model,data)
            bearings,before=cast_lidar(model,data,0.)
            front=np.argmin(np.abs(bearings))
            data.mocap_pos[mocap]=[0.,0.,.4]
            mujoco.mj_forward(model,data)
            _,after=cast_lidar(model,data,0.)
            self.assertGreater(before[front],3.)
            self.assertAlmostEqual(after[front],.7,places=5)
            snapshot=data.mocap_pos.copy()
            data.mocap_pos[mocap]=[0.,1.4,.4]
            mujoco.mj_forward(model,data)
            data.mocap_pos[:]=snapshot
            mujoco.mj_forward(model,data)
            _,restored=cast_lidar(model,data,0.)
            np.testing.assert_allclose(after,restored)

    def test_moving_body_has_real_contacts_with_robot_group(self):
        import mujoco
        with tempfile.TemporaryDirectory() as directory:
            model=make_model(self.fixture(directory),no_obstacle=True,
                             moving_obstacle=CrossingMotion().config())
            data=mujoco.MjData(model)
            data.qpos[:3]=[-.4,0.,.4]
            data.mocap_pos[0]=[0.,0.,.4]
            mujoco.mj_forward(model,data)
            obstacle=model.geom("obstacle_dynamic").id
            self.assertTrue(any(obstacle in (c.geom1,c.geom2) and
                (model.geom_group[c.geom1]==1 or model.geom_group[c.geom2]==1)
                for c in data.contact))



    def test_runner_outputs_wait_resume_and_replay_with_kinematic_robot(self):
        import contextlib
        import io
        import json
        from types import SimpleNamespace
        from unittest.mock import patch
        import mujoco
        import run_dynamic_demo as runner
        from robot import ContactEpisodes

        class KinematicRobot:
            """Real model/rays/contacts, prescribed base motion; no A1 policy."""
            def __init__(self,model,policy,start):
                self.model=model
                self.data=mujoco.MjData(model)
                self.data.qpos[:7]=[*start,.4,1.,0.,0.,0.]
                self.heading=0.
                self.contact_steps=0
                self.contact_names=set()
                self.contact_episodes=ContactEpisodes()
                self.last_local_delta=np.zeros(2)
                self.last_yaw_delta=0.
                mujoco.mj_forward(model,self.data)
            @property
            def xy(self):
                return self.data.qpos[:2].copy()
            @property
            def yaw(self):
                return self.heading
            def advance(self,command,step_hook=None):
                for _ in range(10):
                    self.heading+=.002*command[2]
                    self.data.qpos[:2]+=.002*.5*command[0]*np.array([np.cos(self.heading),np.sin(self.heading)])
                    self.data.qpos[3:7]=[np.cos(self.heading/2),0.,0.,np.sin(self.heading/2)]
                    self.data.time+=.002
                    if step_hook:
                        step_hook(self.data,float(self.data.time))
                    mujoco.mj_forward(self.model,self.data)
                    touched=set()
                    for contact in self.data.contact:
                        for a,b in ((contact.geom1,contact.geom2),(contact.geom2,contact.geom1)):
                            if self.model.geom(a).name.startswith(("obstacle_","wall_")) and self.model.geom_group[b]==1:
                                touched.add(self.model.geom(a).name)
                    self.contact_episodes.update(touched)
                    if touched:
                        self.contact_steps+=1
                        self.contact_names.update(touched)
                self.last_local_delta=np.array([.02*.5*command[0],0.])
                self.last_yaw_delta=.02*command[2]

        with tempfile.TemporaryDirectory() as directory:
            base=Path(directory)
            asset=self.fixture(directory)
            args=SimpleNamespace(a1=asset,policy=base/"unused.pt",output=base/"run",
                direction="left-to-right",crossing_speed=.3,crossing_start=8.,
                crossing_hold=8.,empty=False,speed=.26,clearance=.6,seed=7,
                max_seconds=120.,viewer=False)
            with patch.object(runner,"resolve_assets",return_value=(asset,args.policy)), \
                 patch.object(runner,"A1Robot",KinematicRobot),contextlib.redirect_stdout(io.StringIO()):
                code=runner.run(args)
            report=json.loads((args.output/"mission.json").read_text())
            self.assertEqual(code,0,report)
            self.assertGreaterEqual(report["wait_events"],1)
            self.assertGreaterEqual(report["resume_events"],1)
            self.assertEqual(report["robot_environment_contact_steps"],0)
            self.assertGreater(report["wait_seconds"],2.)
            replay=np.load(args.output/"replay.npz",allow_pickle=False)
            self.assertEqual(replay["mocap_pos"].shape[1:],(1,3))
            self.assertIn("WAIT_OBSTACLE",replay["phase"])
            self.assertGreater(np.ptp(replay["mocap_pos"][:,0,1]),2.)
            replay.close()


    def test_real_wall_near_goal_is_outside_remaining_travel_horizon(self):
        import mujoco
        from dynamic_control import RangeWaitGuard, remaining_route_distance
        with tempfile.TemporaryDirectory() as directory:
            model=make_model(self.fixture(directory),no_obstacle=True)
            data=mujoco.MjData(model)
            yaw=-.15
            data.qpos[:7]=[2.02,.05,.4,np.cos(yaw/2),0.,0.,np.sin(yaw/2)]
            mujoco.mj_forward(model,data)
            bearings,ranges=cast_lidar(model,data,yaw)
            nominal=RangeWaitGuard()
            self.assertEqual(nominal.update(0.,bearings,ranges)[0],"WAIT_OBSTACLE")
            route=remaining_route_distance([[2.02,.05],[2.25,0.]],[2.02,.05],goal=[2.25,0.])
            fixed=RangeWaitGuard()
            self.assertIsNone(fixed.update(0.,bearings,ranges,route)[0])
            self.assertFalse(fixed.waiting)

if __name__=="__main__":
    unittest.main()
