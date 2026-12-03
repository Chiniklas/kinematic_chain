"""Regression checks for independent sidebar edits and visible joint indicators."""
from pathlib import Path
import sys
import unittest
import mujoco
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/analysis"))
from human_hand import apply_pose
from hand_controls import FingerControls
from leap_hand import load_model, check_controls


class HandControlsTests(unittest.TestCase):
    def setUp(self):
        self.model = mujoco.MjModel.from_xml_path(str(ROOT / "assets/human_hand.xml"))
        self.data = mujoco.MjData(self.model)
        apply_pose(self.model, self.data, 0.)

    def test_finger_sliders_are_independent_and_manual_joint_edits_persist(self):
        model, data = self.model, self.data
        controls = FingerControls(model, data)
        for name, (actuator, joints) in controls.groups.items():
            with self.subTest(finger=name):
                before = data.qpos.copy()
                data.ctrl[actuator] = .6
                self.assertTrue(controls.update())
                addresses = model.jnt_qposadr[joints]
                np.testing.assert_allclose(data.qpos[addresses], model.jnt_range[joints, 1] * .6)
                other = np.ones(model.nq, dtype=bool)
                other[addresses] = False
                np.testing.assert_array_equal(data.qpos[other], before[other])
                data.qpos[addresses[-1]] = .123
                self.assertTrue(controls.update())
                self.assertFalse(controls.update())
                self.assertEqual(data.qpos[addresses[-1]], .123)
        np.testing.assert_array_equal(data.qfrc_actuator, 0)

    def test_thumb_has_base_rotation_and_two_measured_phalanges(self):
        model, data = self.model, self.data
        initial = data.site("thumb_mcp_site").xpos.copy()
        data.qpos[model.joint("thumb_cmc").qposadr[0]] = .4
        mujoco.mj_forward(model, data)
        self.assertGreater(np.linalg.norm(data.site("thumb_mcp_site").xpos - initial), .005)
        points = [data.site(name).xpos.copy() for name in ("thumb_mcp_site", "thumb_ip_site", "thumb_tip")]
        np.testing.assert_allclose(np.linalg.norm(np.diff(points, axis=0), axis=1), [.03, .04], atol=1e-10)

    def test_joint_balls_and_axes_stay_at_actual_pivots_from_every_view(self):
        model, data = self.model, self.data
        scene = mujoco.MjvScene(model, maxgeom=400)
        option = mujoco.MjvOption()
        option.geomgroup[3] = 1
        for progress in (0., .5, 1.):
            apply_pose(model, data, progress)
            data.qpos[model.joint("thumb_cmc").qposadr[0]] = model.joint("thumb_cmc").range[0] + progress * np.diff(model.joint("thumb_cmc").range)[0]
            mujoco.mj_forward(model, data)
            for name in ("dorsal", "palmar", "oblique"):
                camera = mujoco.MjvCamera()
                camera.type = mujoco.mjtCamera.mjCAMERA_FIXED
                camera.fixedcamid = model.camera(name).id
                mujoco.mjv_updateScene(model, data, option, None, camera, mujoco.mjtCatBit.mjCAT_ALL, scene)
                for joint in range(model.njnt):
                    joint_name = model.joint(joint).name
                    marker = model.geom(joint_name + "_marker")
                    axis = model.geom(joint_name + "_axis")
                    self.assertEqual(marker.bodyid[0], model.jnt_bodyid[joint])
                    self.assertEqual(marker.group[0], 3)
                    self.assertAlmostEqual(marker.size[0], .0024)
                    np.testing.assert_array_equal(marker.pos, model.jnt_pos[joint])
                    for geom in (marker, axis):
                        np.testing.assert_allclose(data.geom_xpos[geom.id], data.xanchor[joint], atol=1e-12)
                        rendered = next(g for g in scene.geoms[:scene.ngeom] if g.objtype == mujoco.mjtObj.mjOBJ_GEOM and g.objid == geom.id)
                        np.testing.assert_allclose(rendered.pos, data.xanchor[joint], atol=1e-8)
                    direction = data.geom_xmat[axis.id].reshape(3, 3)[:, 2]
                    self.assertAlmostEqual(abs(float(direction @ data.xaxis[joint])), 1.)
        option = mujoco.MjvOption()
        option.geomgroup[3] = 0
        mujoco.mjv_updateScene(model, data, option, None, camera, mujoco.mjtCatBit.mjCAT_ALL, scene)
        marker_ids = {i for i in range(model.ngeom) if model.geom_group[i] == 3}
        self.assertFalse(any(g.objtype == mujoco.mjtObj.mjOBJ_GEOM and g.objid in marker_ids for g in scene.geoms[:scene.ngeom]))

    def test_thumb_has_separate_rotation_and_linked_flexion_controls(self):
        model, data = self.model, self.data
        controls = FingerControls(model, data)
        controls.set_finger("thumb", .5)
        controls.update()
        mcp, ip, cmc = [model.joint(name).qposadr[0] for name in ("thumb_mcp", "thumb_ip", "thumb_cmc")]
        flexion = data.qpos[[mcp, ip]].copy()
        self.assertAlmostEqual(data.qpos[ip], controls.ratio * data.qpos[mcp])
        self.assertAlmostEqual(data.qpos[cmc], model.joint("thumb_cmc").range[0])
        data.ctrl[controls.rotation_control] = 63.
        controls.update()
        np.testing.assert_array_equal(data.qpos[[mcp, ip]], flexion)
        self.assertAlmostEqual(data.qpos[cmc], np.deg2rad(63.))
        data.qpos[ip] = .2
        controls.update()
        self.assertAlmostEqual(data.qpos[ip], .2)
        self.assertAlmostEqual(data.qpos[mcp], .2 / controls.ratio)

    def test_right_hand_views_and_positive_flexion_follow_the_palm_normal(self):
        model, data = self.model, self.data
        rotation = data.body("right_hand").xmat.reshape(3, 3)
        thumb = data.site("thumb_cmc_site").xpos.copy()
        index = data.site("index_mcp_site").xpos.copy()
        for name, sign in (("dorsal", -1), ("palmar", 1)):
            camera = data.camera(name)
            screen_right = camera.xmat.reshape(3, 3)[:, 0]
            self.assertGreater(sign * float((thumb - index) @ screen_right), 0)
        before = data.site("index_tip").xpos.copy()
        data.qpos[model.joint("index_mcp").qposadr[0]] = .1
        mujoco.mj_forward(model, data)
        displacement_in_hand = rotation.T @ (data.site("index_tip").xpos - before)
        self.assertLess(displacement_in_hand[2], -.001)

    def test_thumb_retains_inspire_flexion_limits_and_couplings(self):
        from tiangong_models import load_model as load_inspire
        model = self.model
        source, _ = load_inspire("hand")
        self.assertEqual((model.njnt, model.neq), (16, 2))
        np.testing.assert_allclose(model.eq_data[:, :5], source.eq_data[-2:, :5])
        for i, name in enumerate(("thumb_metacarpal", "thumb_mcp", "thumb_ip"), 1):
            np.testing.assert_allclose(model.joint(name).range, source.joint(f"thumb_joint_{i}").range, atol=1e-11)
        np.testing.assert_allclose(np.rad2deg(model.joint("thumb_cmc").range), [0., 90.])
        np.testing.assert_allclose(model.actuator("thumb_rotation_deg").ctrlrange, [0., 90.])

    def test_thumb_flexion_plane_angle_is_measured_relative_to_palm(self):
        model, data = self.model, self.data
        controls = FingerControls(model, data)
        palm_normal = data.body("right_hand").xmat.reshape(3, 3)[:, 2]
        for degrees in (0., 22.5, 45., 67.5, 90.):
            for flexion in (0., .5, 1.):
                data.ctrl[controls.rotation_control] = degrees
                data.ctrl[model.actuator("thumb_flexion").id] = flexion
                controls.update()
                root = data.site("thumb_metacarpal_site").xpos
                for name in ("thumb_metacarpal", "thumb_mcp", "thumb_ip"):
                    normal = data.xaxis[model.joint(name).id]
                    angle = np.rad2deg(np.arctan2(np.linalg.norm(np.cross(normal, palm_normal)), abs(normal @ palm_normal)))
                    self.assertAlmostEqual(angle, degrees, places=7)
                    for site in ("thumb_mcp_site", "thumb_ip_site", "thumb_tip"):
                        self.assertAlmostEqual(float((data.site(site).xpos - root) @ normal), 0., places=10)
                self.assertAlmostEqual(data.qpos[model.joint("thumb_cmc").qposadr[0]], np.deg2rad(degrees))

    def test_thumb_controls_and_manual_edits_obey_limits(self):
        model, data = self.model, self.data
        controls = FingerControls(model, data)
        cmc = model.joint("thumb_cmc").qposadr[0]
        for value, expected in ((-3., model.joint("thumb_cmc").range[0]), (100., model.joint("thumb_cmc").range[1])):
            data.ctrl[controls.rotation_control] = value
            controls.update()
            self.assertAlmostEqual(data.qpos[cmc], expected)
            self.assertTrue(0 <= data.ctrl[controls.rotation_control] <= 90)
        for value, expected in ((-4., model.joint("thumb_cmc").range[0]), (4., model.joint("thumb_cmc").range[1])):
            data.qpos[cmc] = value
            controls.update()
            self.assertAlmostEqual(data.qpos[cmc], expected)
        for name in ("thumb_metacarpal", "thumb_mcp", "thumb_ip"):
            joint = model.joint(name)
            for value in (-4., 4.):
                data.qpos[joint.qposadr[0]] = value
                controls.update()
                self.assertTrue(np.all(data.qpos >= model.jnt_range[:, 0] - 1e-10))
                self.assertTrue(np.all(data.qpos <= model.jnt_range[:, 1] + 1e-10))
                self.assertAlmostEqual(data.qpos[model.joint("thumb_mcp").qposadr[0]], data.qpos[model.joint("thumb_metacarpal").qposadr[0]])
                self.assertAlmostEqual(data.qpos[model.joint("thumb_ip").qposadr[0]], .8 * data.qpos[model.joint("thumb_mcp").qposadr[0]])
        controls.reset()
        self.assertAlmostEqual(data.qpos[cmc], model.joint("thumb_cmc").range[0])

    def test_thumb_stays_clear_of_main_palm_across_control_range(self):
        model, data = self.model, self.data
        controls = FingerControls(model, data)
        hand_rotation = data.body("right_hand").xmat.reshape(3, 3).T
        def vertices_in_hand(name):
            geom = model.geom(name)
            mesh = model.geom_dataid[geom.id]
            start, count = model.mesh_vertadr[mesh], model.mesh_vertnum[mesh]
            points = model.mesh_vert[start:start + count] @ data.geom_xmat[geom.id].reshape(3, 3).T + data.geom_xpos[geom.id]
            return points @ hand_rotation.T
        palm_bottom = vertices_in_hand("palm")[:, 2].min()
        # Separation of actual mesh vertices by the palmar plane is a
        # conservative clearance check, independent of collision filtering.
        for rotation in np.linspace(0., 1., 25):
            for flexion in np.linspace(0., 1., 25):
                data.ctrl[controls.rotation_control] = rotation * 90.
                data.ctrl[model.actuator("thumb_flexion").id] = flexion
                controls.update()
                for name in ("thumb_base_visual", "thumb_metacarpal_shape", "thumb_proximal_shape", "thumb_distal_shape"):
                    self.assertLess(vertices_in_hand(name)[:, 2].max(), palm_bottom - .0015)

    def test_leap_position_actuators_track_small_steps_under_gravity(self):
        for side in ("right", "left"):
            with self.subTest(side=side):
                model, _ = load_model(side)
                report = check_controls(model, side)
                self.assertEqual(report["status"], "passed")
                self.assertEqual(len(report["responses"]), 32)


if __name__ == "__main__":
    unittest.main()
