"""Simulation-only scene dynamics and passive contact measurements."""
import math

import mujoco
import numpy as np

from .bench_scenes import hand_x


class BenchTrial:
    def __init__(self, scene, model, data, item, break_force):
        self.scene = scene
        self.model = model
        self.data = data
        self.item = scene.objects[0] if item == "auto" else item
        if self.item not in scene.objects:
            raise ValueError(f"item must be one of {scene.objects}")
        if not math.isfinite(break_force) or break_force <= 0:
            raise ValueError("break_force_n must be positive and finite")
        self.threshold = break_force
        self.body = model.body(self.item).id
        self.fingers = [model.body("finger_"+side+"_link").id for side in ("left", "right")]
        self.supports = {model.body("task_table").id}
        if scene.name == "t1":
            self.supports.add(model.body("tray").id)
        if scene.name == "t2":
            self.hand = model.body("dummy_hand").mocapid[0]
            self.zone = model.geom("keepout").id
            # Include visual link meshes (convex distance proxies), fingers and payload.
            self.probes = np.array([
                i for i, body in enumerate(model.geom_bodyid)
                if model.body(body).name.startswith(("link", "end_link", "finger_"))
                or body == self.body
            ])
            self.bounds = model.geom_aabb[self.probes]
        self.reset()

    def reset(self):
        self.force = np.zeros(3)
        self.peak = np.zeros(3)
        self.clearance = self.min_clearance = None
        self.start_z = float(self.model.body_pos[self.body, 2])
        self.max_lift = 0.0
        self.was_lifted = False
        self.impact = 0.0
        self.goal = self.data.site(self.item+"_goal").xpos.copy()

    def before_step(self):
        if self.scene.name == "t2":
            self.data.mocap_pos[self.hand, 0] = hand_x(self.data.time)

    def _clearance(self):
        # The moving box stays axis-aligned. Cull distant link meshes with
        # their world AABBs before running MuJoCo's convex distance queries.
        mat = self.data.geom_xmat[self.probes].reshape(-1, 3, 3)
        centers = self.data.geom_xpos[self.probes] + np.einsum("ijk,ik->ij", mat, self.bounds[:, :3])
        half_sizes = np.einsum("ijk,ik->ij", np.abs(mat), self.bounds[:, 3:])
        gap = np.abs(centers - self.data.geom_xpos[self.zone]) - half_sizes
        lower = (gap - self.model.geom_size[self.zone]).max(axis=1)
        closest = 2.
        for idx in np.argsort(lower):
            if lower[idx] > max(0., closest):
                break
            distance = mujoco.mj_geomDistance(
                self.model, self.data, self.zone, self.probes[idx], 2., None
            )
            closest = min(closest, distance)
        return closest

    def measure(self):
        model, data = self.model, self.data
        self.force.fill(0)
        wrench = np.empty(6)
        for i, c in enumerate(data.contact):
            a, b = model.geom_bodyid[c.geom]
            if self.body not in (a, b):
                continue
            other = b if a == self.body else a
            if other in self.fingers:
                channel = self.fingers.index(other)
            elif other in self.supports:
                channel = 2
            else:
                continue
            mujoco.mj_contactForce(model, data, i, wrench)
            self.force[channel] += max(0., wrench[0])
        np.maximum(self.peak, self.force, out=self.peak)
        height = data.xpos[self.body, 2] - self.start_z
        self.max_lift = max(self.max_lift, height)
        if height > .02:
            self.was_lifted = True
        if self.was_lifted:
            self.impact = max(self.impact, self.force[2])
        if self.scene.name == "t2":
            self.clearance = self._clearance()
            if self.min_clearance is None or self.clearance < self.min_clearance:
                self.min_clearance = self.clearance

    def overlay(self):
        state = self.snapshot()
        rows = [
            f"{self.scene.name.upper()}  |  {self.item}  |  {self.data.time:.1f} s",
            f"Finger L / R   {self.force[0]:.2f} / {self.force[1]:.2f} N",
            f"Max lift   {1000*self.max_lift:.1f} mm",
            f"XY error   {1000*state['xy_error_m']:.1f} mm",
        ]
        if self.scene.name == "t1":
            rows.append(f"Landing peak   {self.impact:.2f} N")
            rows.append(f"Break proxy   {state['break_proxy']}  ({self.threshold:g} N)")
        if self.clearance is not None:
            rows.append(f"Zone gap / min   {1000*self.clearance:.1f} / {1000*self.min_clearance:.1f} mm")
        return "\n".join(rows + ["R   Reset scene"])

    def snapshot(self):
        pos = self.data.xpos[self.body]
        result = {
            "item": self.item, "max_lift_m": float(self.max_lift),
            "goal_xy_m": self.goal[:2].tolist(),
            "xy_error_m": float(np.linalg.norm(pos[:2]-self.goal[:2])),
            "finger_n": self.force[:2].tolist(), "peak_finger_n": self.peak[:2].tolist(),
            "support_n": float(self.force[2]), "landing_peak_n": float(self.impact),
        }
        if self.scene.name == "t1":
            result.update(break_force_n=self.threshold, break_proxy=bool(
                max(self.peak[0], self.peak[1], self.impact) > self.threshold))
        if self.scene.name == "t2":
            result.update(hand_x_m=float(self.data.mocap_pos[self.hand, 0]),
                          clearance_m=self.clearance, min_clearance_m=self.min_clearance)
        return result
