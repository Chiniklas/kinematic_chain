"""MuJoCo sidebar pose controls and visible joint indicators."""
from __future__ import annotations

import math
import time
import numpy as np
import mujoco

FINGERS = ("thumb", "index", "middle", "ring", "little")


class FingerControls:
    """Independent finger curl and spread, plus thumb flexion and rotation."""
    def __init__(self, model, data):
        self.model, self.data = model, data
        self.groups = {}
        for name in FINGERS:
            joints = [i for i in range(model.njnt) if model.joint(i).name.startswith(name + "_") and model.joint(i).name != "thumb_cmc" and not model.joint(i).name.endswith("_spread")]
            actuator = "thumb_flexion" if name == "thumb" else name + "_curl"
            self.groups[name] = (model.actuator(actuator).id, np.asarray(joints))
        self.spreads = {name: (model.actuator(name + "_spread_deg").id, model.joint(name + "_spread").id)
                        for name in FINGERS if name != "thumb"}
        self.rotation_control = model.actuator("thumb_rotation_deg").id
        self.cmc = model.joint("thumb_cmc").id
        self.flexion_root = model.joint("thumb_metacarpal").id
        self.mcp = model.joint("thumb_mcp").id
        self.ip = model.joint("thumb_ip").id
        from robot_hand_viewer import coupling_rows
        self.couplings = coupling_rows(model)
        self.ratio = model.jnt_range[self.ip, 1] / model.jnt_range[self.mcp, 1]
        self.marker_control = model.actuator("joint_balls").id
        self.previous_ctrl = data.ctrl.copy()
        self.previous_qpos = data.qpos.copy()

    def set_finger(self, name, value):
        actuator, joints = self.groups[name]
        value = float(np.clip(value, *self.model.actuator_ctrlrange[actuator]))
        self.data.ctrl[actuator] = value
        self.data.qpos[self.model.jnt_qposadr[joints]] = self.model.jnt_range[joints, 0] + value * np.diff(self.model.jnt_range[joints], axis=1).ravel()

    def set_all(self, value):
        for name in FINGERS:
            self.set_finger(name, value)
        mujoco.mj_forward(self.model, self.data)
        self.remember()

    def reset(self):
        for actuator, joint in self.spreads.values():
            self.data.ctrl[actuator] = 0.
            self.data.qpos[self.model.jnt_qposadr[joint]] = 0.
        self.data.ctrl[self.rotation_control] = np.rad2deg(self.model.jnt_range[self.cmc, 0])
        self.data.qpos[self.model.jnt_qposadr[self.cmc]] = self.model.jnt_range[self.cmc, 0]
        self.set_all(0.)

    def remember(self):
        self.previous_ctrl[:] = self.data.ctrl
        self.previous_qpos[:] = self.data.qpos

    def update(self):
        edited = np.abs(self.data.qpos - self.previous_qpos) > 1e-10
        self.data.ctrl[:] = np.clip(self.data.ctrl, self.model.actuator_ctrlrange[:, 0], self.model.actuator_ctrlrange[:, 1])
        self.data.qpos[:] = np.clip(self.data.qpos, self.model.jnt_range[:, 0], self.model.jnt_range[:, 1])
        group_edit = False
        for name, (actuator, _) in self.groups.items():
            if not np.isclose(self.data.ctrl[actuator], self.previous_ctrl[actuator], atol=1e-10, rtol=0):
                self.set_finger(name, self.data.ctrl[actuator])
                group_edit = True
        cmc_address = self.model.jnt_qposadr[self.cmc]
        if abs(self.data.ctrl[self.rotation_control] - self.previous_ctrl[self.rotation_control]) > 1e-10:
            self.data.qpos[cmc_address] = np.deg2rad(self.data.ctrl[self.rotation_control])
            group_edit = True
        for actuator, joint in self.spreads.values():
            address = self.model.jnt_qposadr[joint]
            if abs(self.data.ctrl[actuator] - self.previous_ctrl[actuator]) > 1e-10:
                self.data.qpos[address] = np.deg2rad(self.data.ctrl[actuator])
                group_edit = True
            elif edited[address]:
                self.data.ctrl[actuator] = np.rad2deg(self.data.qpos[address])
        # A manual edit to either dependent flexion hinge moves the same
        # single flexion input, preserving both Inspire coupling equations.
        if not group_edit:
            for child, parent, coefficients in reversed(self.couplings):
                c, p = self.model.jnt_qposadr[[child, parent]]
                if edited[c] and not edited[p]:
                    self.data.qpos[p] = np.clip((self.data.qpos[c] - coefficients[0]) / coefficients[1], *self.model.jnt_range[parent])
                    edited[p] = True
        from robot_hand_viewer import expand_couplings
        expand_couplings(self.model, self.data)
        self.data.qvel[:] = 0
        mujoco.mj_forward(self.model, self.data)
        self.remember()
        return group_edit or bool(edited.any())

    @property
    def show_markers(self):
        return self.data.ctrl[self.marker_control] >= .5


def run_human_viewer(model, data, layout, smoke_seconds=0):
    import mujoco.viewer
    from robot_hand_viewer import managed_viewer
    from human_hand import HAND_TO_WORLD, apply_opposition_pose
    controls = FingerControls(model, data)
    state = {"animate": False, "start": time.monotonic(), "reset": False, "opposition": None}

    def on_key(key):
        if key == 32:
            state["animate"] = not state["animate"]
            state["start"] = time.monotonic()
        elif key in (49, 50):
            state["opposition"] = "index" if key == 49 else "middle"
        elif key in (82, 114):
            state["reset"] = True

    print("RIGHT SIDEBAR: Control = per-finger curl and spread + joint-ball visibility; Joint = individual hinges.")
    print("Thumb controls: rotation 0–90 degrees relative to palm plane; separate coupled metacarpal/MCP/IP flexion. Positive flexion closes toward the palm. Space: animate; R: reset; 1: index opposition; 2: middle opposition. Drag: rotate; scroll: zoom.")
    started = time.monotonic()
    with managed_viewer(model, data, key_callback=on_key,
                                     show_left_ui=False, show_right_ui=True) as viewer:
        with viewer.lock():
            camera = layout["cameras"]["oblique"]
            target = HAND_TO_WORLD @ np.asarray(camera["target_mm"]) / 1000
            direction = HAND_TO_WORLD @ np.asarray(camera["position_mm"]) / 1000 - target
            viewer.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
            viewer.cam.lookat[:] = target
            viewer.cam.distance = float(np.linalg.norm(direction))
            viewer.cam.azimuth = math.degrees(math.atan2(-direction[1], -direction[0]))
            viewer.cam.elevation = math.degrees(math.asin(-direction[2] / viewer.cam.distance))
            viewer.opt.sitegroup[:] = 0
            viewer.opt.geomgroup[3] = int(controls.show_markers)
        print("Viewer ready: 4 curl + 4 spread sliders + 2 thumb controls; 20 hinges, 18 independent DOFs; joint-pivot spheres and attached axes.", flush=True)
        while viewer.is_running():
            viewer.sync()
            with viewer.lock():
                if controls.update():
                    state["animate"] = False
                if state["reset"]:
                    controls.reset()
                    state.update(animate=False, reset=False)
                if state["opposition"]:
                    finger = state["opposition"]
                    apply_opposition_pose(model, data, finger, layout["opposition_poses"][finger])
                    controls.remember()
                    state.update(animate=False, opposition=None)
                if state["animate"]:
                    controls.set_all(.5 - .5 * math.cos((time.monotonic() - state["start"]) * math.pi / 3))
                viewer.opt.geomgroup[3] = int(controls.show_markers)
            if smoke_seconds and time.monotonic() - started >= smoke_seconds:
                break
            time.sleep(.015)
