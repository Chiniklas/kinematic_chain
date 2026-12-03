"""Shared native MuJoCo viewer for downloaded/extracted robot XML models."""
from __future__ import annotations

import math
import threading
from contextlib import contextmanager
import time
import numpy as np
import mujoco


@contextmanager
def managed_viewer(model, data, **kwargs):
    """Keep the passive viewer's render thread alive through GLX cleanup."""
    import mujoco.viewer
    existing = set(threading.enumerate())
    handle = mujoco.viewer.launch_passive(model, data, **kwargs)
    render_threads = [thread for thread in threading.enumerate()
                      if thread not in existing and "_launch_internal" in thread.name]
    try:
        yield handle
    finally:
        handle.close()
        for thread in render_threads:
            thread.join(timeout=5)


def coupling_rows(model):
    return [(int(model.eq_obj1id[i]), int(model.eq_obj2id[i]), model.eq_data[i, :5].copy())
            for i in range(model.neq) if model.eq_type[i] == mujoco.mjtEq.mjEQ_JOINT and model.eq_obj2id[i] >= 0]


def expand_couplings(model, data):
    for _ in range(max(1, model.neq)):
        for child, parent, coefficients in coupling_rows(model):
            child_address, parent_address = model.jnt_qposadr[[child, parent]]
            x = data.qpos[parent_address] - model.qpos0[parent_address]
            data.qpos[child_address] = model.qpos0[child_address] + np.polynomial.polynomial.polyval(x, coefficients)


def neutral(model, data):
    mujoco.mj_resetData(model, data)
    for actuator in range(model.nu):
        joint = model.actuator_trnid[actuator, 0]
        value = float(np.clip(0., *model.actuator_ctrlrange[actuator]))
        data.ctrl[actuator] = value
        data.qpos[model.jnt_qposadr[joint]] = value
    expand_couplings(model, data)
    mujoco.mj_forward(model, data)


def accept_joint_edits(model, data, before):
    changed = np.flatnonzero(np.abs(data.qpos - before) > 1e-10)
    parents = {child: (parent, coef) for child, parent, coef in coupling_rows(model)}
    actuators = {int(model.actuator_trnid[i, 0]): i for i in range(model.nu)}
    for address in changed:
        joint = int(np.flatnonzero(model.jnt_qposadr == address)[0])
        value = data.qpos[address]
        while joint not in actuators and joint in parents:
            parent, coef = parents[joint]
            if np.any(np.abs(coef[2:]) > 1e-12) or abs(coef[1]) < 1e-12:
                break
            value = (value - model.qpos0[model.jnt_qposadr[joint]] - coef[0]) / coef[1] + model.qpos0[model.jnt_qposadr[parent]]
            joint = parent
        if joint in actuators:
            index = actuators[joint]
            data.ctrl[index] = np.clip(value, *model.actuator_ctrlrange[index])
    if len(changed):
        expand_couplings(model, data)
    return bool(len(changed))


def camera_for(model, data):
    finite = model.geom_type != mujoco.mjtGeom.mjGEOM_PLANE
    positions, radii = data.geom_xpos[finite], model.geom_rbound[finite, None]
    lower, upper = np.min(positions - radii, axis=0), np.max(positions + radii, axis=0)
    camera = mujoco.MjvCamera()
    camera.type = mujoco.mjtCamera.mjCAMERA_FREE
    camera.lookat[:] = (lower + upper) / 2
    camera.distance = float(np.linalg.norm(upper - lower) * 1.15)
    camera.azimuth = model.vis.global_.azimuth
    camera.elevation = model.vis.global_.elevation
    return camera


def visual_options(model):
    for index in range(model.ngeom):
        if "_collision" in (model.geom(index).name or ""):
            model.geom_group[index] = 4
    option = mujoco.MjvOption()
    option.geomgroup[4] = 0
    return option


def render_preview(model, data, path):
    from PIL import Image
    model.vis.global_.offwidth = 1100
    model.vis.global_.offheight = 1100
    with mujoco.Renderer(model, height=1100, width=1100) as renderer:
        renderer.update_scene(data, camera=camera_for(model, data), scene_option=visual_options(model))
        Image.fromarray(renderer.render().copy()).save(path)


def run_viewer(model, data, smoke_seconds=0, title="Robot hand", closure_controls=None):
    import mujoco.viewer
    state = {"animate": False, "start": time.monotonic(), "reset": False}
    def key_callback(key):
        if key == 32:
            state["animate"] = not state["animate"]
            state["start"] = time.monotonic()
        elif key in (82, 114):
            state["reset"] = True
    started = time.monotonic()
    with managed_viewer(model, data, key_callback=key_callback,
                                     show_left_ui=False, show_right_ui=True) as viewer:
        camera = camera_for(model, data)
        options = visual_options(model)
        with viewer.lock():
            viewer.opt.geomgroup[:] = options.geomgroup
            viewer.cam.type = camera.type
            viewer.cam.lookat[:] = camera.lookat
            viewer.cam.distance = camera.distance
            viewer.cam.azimuth = camera.azimuth
            viewer.cam.elevation = camera.elevation
        print(f"{title} viewer ready: {model.nu} independent sidebar control targets. Space: curl; R: reset.", flush=True)
        while viewer.is_running():
            frame = time.monotonic()
            before_qpos, before_ctrl = data.qpos.copy(), data.ctrl.copy()
            viewer.sync()
            with viewer.lock():
                edited = accept_joint_edits(model, data, before_qpos)
                if edited or not np.allclose(data.ctrl, before_ctrl, atol=1e-10, rtol=0):
                    state["animate"] = False
                if state["reset"]:
                    neutral(model, data)
                    state.update(reset=False, animate=False)
                if state["animate"]:
                    fraction = .5 - .5 * math.cos((time.monotonic() - state["start"]) * math.pi / 3)
                    for i in range(model.nu):
                        name = model.joint(model.actuator_trnid[i, 0]).name
                        if closure_controls is not None and name not in closure_controls:
                            continue
                        if name.endswith(("_rot", "_axl")):
                            continue
                        home = float(np.clip(0., *model.actuator_ctrlrange[i]))
                        data.ctrl[i] = home + .6 * fraction * (model.actuator_ctrlrange[i, 1] - home)
                for _ in range(max(1, round(.016 / model.opt.timestep))):
                    mujoco.mj_step(model, data)
            if smoke_seconds and time.monotonic() - started >= smoke_seconds:
                break
            time.sleep(max(0, .016 - (time.monotonic() - frame)))
