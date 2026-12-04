"""A1 TorchScript locomotion and joint PD control.

Adapted from Dog_demo's sim_navigation.py, MIT (c) 2026 Jiangchen.
See THIRD_PARTY_NOTICES.md and LICENSE for attribution.
"""
from __future__ import annotations

import math
from pathlib import Path

import numpy as np

from scene import JOINTS

CONTROL_DT = .02
NOMINAL = np.array([-.15, .55, -1.5, .15, .55, -1.5,
                    -.15, .7, -1.5, .15, .7, -1.5])


def quaternion_yaw(quaternion):
    """Yaw from a simulated IMU attitude sample, ordered [w, x, y, z]."""
    w, x, y, z = quaternion
    return math.atan2(2.*(w*z+x*y), 1.-2.*(y*y+z*z))


def planar_increment(world_delta, yaw_start, yaw_end):
    """Convert integrated velocity to a local increment at midpoint heading.

    The SLAM estimator receives only this increment, never an absolute position.
    """
    turn = (yaw_end-yaw_start+math.pi) % (2*math.pi)-math.pi
    heading = yaw_start+.5*turn
    c, s = math.cos(heading), math.sin(heading)
    local = np.array([[c, s], [-s, c]]) @ np.asarray(world_delta)
    return local, turn


class ContactEpisodes:
    """Count continuous environment-contact intervals, rather than solver contacts."""
    def __init__(self):
        self.active = False
        self.events = 0

    def update(self, touching):
        touching = bool(touching)
        if touching and not self.active:
            self.events += 1
        self.active = touching


class A1Robot:
    def __init__(self, model, policy_path: Path, start):
        import mujoco
        import torch

        self.mujoco, self.torch = mujoco, torch
        torch.set_num_threads(2)
        self.model = model
        self.data = mujoco.MjData(model)
        self.policy = torch.jit.load(str(policy_path), map_location="cpu").eval()
        if not hasattr(self.policy, "act_inference"):
            raise ValueError("Policy must expose act_inference; use the documented SimEnv policy.")
        self.positions = np.array([model.joint(j).qposadr[0] for j in JOINTS])
        self.velocities = np.array([model.joint(j).dofadr[0] for j in JOINTS])
        self.trunk = model.body("trunk").id
        self.data.qpos[:7] = [*start, .325, 1., 0., 0., 0.]
        self.data.qpos[self.positions] = NOMINAL
        self.action = np.zeros(12)
        self.history = np.zeros((5, 45), dtype=np.float32)
        self.environment = {i for i in range(model.ngeom)
                            if model.geom(i).name.startswith(("obstacle_", "wall_"))}
        self.robot_geoms = {i for i in range(model.ngeom) if model.geom_group[i] == 1}
        self.last_local_delta = np.zeros(2)
        self.last_yaw_delta = 0.
        self.contact_steps = 0
        self.contact_episodes = ContactEpisodes()
        self.contact_names = set()
        mujoco.mj_forward(model, self.data)

    @property
    def xy(self):
        return self.data.qpos[:2].copy()

    @property
    def rotation(self):
        return self.data.xmat[self.trunk].reshape(3, 3)

    @property
    def yaw(self):
        r = self.rotation
        return math.atan2(r[1, 0], r[0, 0])

    def advance(self, command, step_hook=None):
        mj, torch = self.mujoco, self.torch
        velocity = np.zeros(6)
        mj.mj_objectVelocity(self.model, self.data, mj.mjtObj.mjOBJ_BODY, self.trunk, velocity, 1)
        observation = np.concatenate((.25*velocity[:3], -self.rotation[2],
                                      command*np.array([2., 2., .25]),
                                      self.data.qpos[self.positions]-NOMINAL,
                                      .05*self.data.qvel[self.velocities], self.action))
        self.history[:-1] = self.history[1:]
        self.history[-1] = observation
        with torch.inference_mode():
            action = self.policy.act_inference(torch.from_numpy(self.history.reshape(1, -1)))
        self.action = action[0].detach().cpu().numpy()
        if self.action.shape != (12,) or not np.isfinite(self.action).all():
            raise RuntimeError("Invalid locomotion policy output.")
        target = NOMINAL+.25*self.action
        # Virtual odometry sensor: integrate root-joint velocity at the physics
        # rate. A single post-step body-twist sample was inconsistent with the
        # recorded base motion in the first physical run.
        yaw_start = quaternion_yaw(self.data.qpos[3:7])
        world_delta = np.zeros(2)
        previous_velocity = self.data.qvel[:2].copy()
        for _ in range(round(CONTROL_DT/self.model.opt.timestep)):
            self.data.ctrl[:] = np.clip(80*(target-self.data.qpos[self.positions])
                                       -self.data.qvel[self.velocities], -33.5, 33.5)
            if step_hook is not None:
                step_hook(self.data, float(self.data.time)+self.model.opt.timestep)
            mj.mj_step(self.model, self.data)
            current_velocity = self.data.qvel[:2].copy()
            world_delta += .5*(previous_velocity+current_velocity)*self.model.opt.timestep
            previous_velocity = current_velocity
            touched = set()
            for contact in self.data.contact:
                a, b = int(contact.geom1), int(contact.geom2)
                if a in self.environment and b in self.robot_geoms:
                    touched.add(a)
                if b in self.environment and a in self.robot_geoms:
                    touched.add(b)
            self.contact_episodes.update(touched)
            if touched:
                self.contact_steps += 1
                self.contact_names.update(self.model.geom(i).name for i in touched)
        yaw_end = quaternion_yaw(self.data.qpos[3:7])
        self.last_local_delta, self.last_yaw_delta = planar_increment(
            world_delta, yaw_start, yaw_end)
        if not np.isfinite(self.data.qpos).all():
            raise RuntimeError("Non-finite simulator state.")
        if self.rotation[2, 2] < .65 or self.data.qpos[2] < .15:
            raise RuntimeError("A1 lost balance.")
