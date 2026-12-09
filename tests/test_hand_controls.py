"""Regression checks for independent sidebar edits and visible joint indicators."""
from pathlib import Path
import sys
import unittest
import mujoco
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src/analysis"))
from human_hand import apply_pose, apply_opposition_pose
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
        points = [data.site(name).xpos.copy() for name in ("thumb_metacarpal_site", "thumb_mcp_site", "thumb_ip_site", "thumb_tip")]
        np.testing.assert_allclose(np.linalg.norm(np.diff(points, axis=0), axis=1), [.06, .03, .03], atol=1e-10)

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
        thumb = data.site("thumb_tip").xpos.copy()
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
        self.assertEqual((model.njnt, model.neq), (20, 2))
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

    def test_thumb_attaches_directly_to_palm_and_distal_links_stay_clear(self):
        model, data = self.model, self.data
        controls = FingerControls(model, data)
        self.assertNotIn("thumb_socket", [model.geom(i).name for i in range(model.ngeom)])
        root = model.body("thumb_metacarpal_body")
        self.assertEqual(root.parentid[0], model.body("right_hand").id)
        self.assertEqual(model.joint("thumb_cmc").bodyid[0], root.id)
        self.assertEqual(model.joint("thumb_metacarpal").bodyid[0], root.id)
        np.testing.assert_array_equal(model.joint("thumb_cmc").pos, model.joint("thumb_metacarpal").pos)
        skin = [model.geom(i).name for i in range(model.ngeom)
                if model.geom(i).name.startswith("thumb_") and model.geom_group[i] != 3]
        self.assertCountEqual(skin, ["thumb_metacarpal_shape", "thumb_proximal_shape", "thumb_distal_shape"])
        self.assertNotIn("thumb_cmc_body", [model.body(i).name for i in range(model.nbody)])
        palm = model.geom("palm").id
        for rotation in np.linspace(0., 90., 25):
            for flexion in np.linspace(0., 1., 25):
                data.ctrl[controls.rotation_control] = rotation
                data.ctrl[model.actuator("thumb_flexion").id] = flexion
                controls.update()
                # The adjacent root skin must meet the palm throughout motion.
                root_distance = mujoco.mj_geomDistance(model, data, model.geom("thumb_metacarpal_shape").id, palm, 1., None)
                self.assertLessEqual(root_distance, 1e-6)
                for name in ("thumb_proximal_shape", "thumb_distal_shape"):
                    distance = mujoco.mj_geomDistance(model, data, model.geom(name).id, palm, 1., None)
                    self.assertGreaterEqual(distance, -1e-6, (rotation, flexion, name))

    def test_finger_spread_is_sideways_independent_and_preserves_lengths(self):
        model, data = self.model, self.data
        controls = FingerControls(model, data)
        hand_rotation = data.body("right_hand").xmat.reshape(3, 3)
        for name, (actuator, joint) in controls.spreads.items():
            apply_pose(model, data, 0.)
            controls.remember()
            before = data.qpos.copy()
            origin = data.site(name + "_mcp_site").xpos.copy()
            initial = hand_rotation.T @ (data.site(name + "_tip").xpos - origin)
            for degrees in (-20., 20.):
                data.ctrl[actuator] = degrees
                self.assertTrue(controls.update())
                address = model.jnt_qposadr[joint]
                self.assertAlmostEqual(data.qpos[address], np.deg2rad(degrees))
                other = np.arange(model.nq) != address
                np.testing.assert_array_equal(data.qpos[other], before[other])
                vector = hand_rotation.T @ (data.site(name + "_tip").xpos - origin)
                self.assertAlmostEqual(vector[2], initial[2], places=10)
                self.assertAlmostEqual(np.linalg.norm(vector), np.linalg.norm(initial), places=10)
                self.assertAlmostEqual(np.arctan2(vector[1], vector[0]), np.deg2rad(degrees), places=10)
                controls.set_finger(name, .7)
                controls.update()
                self.assertAlmostEqual(data.qpos[address], np.deg2rad(degrees))
                controls.set_finger(name, 0.)
                controls.update()
            controls.reset()

    def test_spread_manual_edits_limits_animation_and_reset(self):
        model, data = self.model, self.data
        controls = FingerControls(model, data)
        for actuator, joint in controls.spreads.values():
            address = model.jnt_qposadr[joint]
            for degrees in (-100., 100.):
                data.ctrl[actuator] = degrees
                controls.update()
                self.assertAlmostEqual(data.qpos[address], np.deg2rad(np.clip(degrees, -20, 20)))
            data.qpos[address] = .12
            self.assertTrue(controls.update())
            self.assertAlmostEqual(data.ctrl[actuator], np.rad2deg(.12))
            self.assertFalse(controls.update())
        controls.set_all(.8)
        for actuator, joint in controls.spreads.values():
            self.assertAlmostEqual(data.qpos[model.jnt_qposadr[joint]], .12)
        controls.reset()
        for actuator, joint in controls.spreads.values():
            self.assertEqual(data.qpos[model.jnt_qposadr[joint]], 0.)
            self.assertEqual(data.ctrl[actuator], 0.)

    def test_curl_caps_apply_to_sliders_scripted_poses_and_animation(self):
        model, data = self.model, self.data
        controls = FingerControls(model, data)
        for name, cap in (("index", .845), ("little", .705)):
            actuator, joints = controls.groups[name]
            self.assertEqual(model.actuator_ctrlrange[actuator, 1], cap)
            controls.set_finger(name, 1.)
            self.assertEqual(data.ctrl[actuator], cap)
            np.testing.assert_allclose(data.qpos[model.jnt_qposadr[joints]], model.jnt_range[joints, 1] * cap)
            data.ctrl[actuator] = 100.
            controls.update()
            self.assertEqual(data.ctrl[actuator], cap)
        controls.set_all(1.)
        self.assertEqual(data.ctrl[model.actuator("index_curl").id], .845)
        self.assertEqual(data.ctrl[model.actuator("little_curl").id], .705)
        apply_pose(model, data, 1.)
        self.assertEqual(data.ctrl[model.actuator("index_curl").id], .845)
        self.assertEqual(data.ctrl[model.actuator("little_curl").id], .705)

    def test_index_and_middle_opposition_presets_touch_without_interpenetration(self):
        import yaml
        layout = yaml.safe_load((ROOT / "assets/human_hand_layout.yaml").read_text())
        model, data = self.model, self.data
        for name in ("index", "middle"):
            apply_opposition_pose(model, data, name, layout["opposition_poses"][name])
            gap = mujoco.mj_geomDistance(model, data, model.geom("thumb_distal_shape").id,
                                        model.geom(name + "_distal_shape").id, 1., None)
            self.assertGreaterEqual(gap, -1e-6)
            self.assertLessEqual(gap, 1e-5)  # 0.01 mm geometric contact tolerance.
            self.assertTrue(np.all(data.ctrl <= model.actuator_ctrlrange[:, 1]))
            self.assertTrue(np.all(data.ctrl >= model.actuator_ctrlrange[:, 0]))
            for thumb in ("metacarpal", "proximal", "distal"):
                for finger in ("proximal", "middle", "distal"):
                    distance = mujoco.mj_geomDistance(model, data, model.geom("thumb_" + thumb + "_shape").id,
                                                    model.geom(name + "_" + finger + "_shape").id, 1., None)
                    self.assertGreaterEqual(distance, -1e-6, (name, thumb, finger))

    def test_leap_position_actuators_track_small_steps_under_gravity(self):
        for side in ("right", "left"):
            with self.subTest(side=side):
                model, _ = load_model(side)
                report = check_controls(model, side)
                self.assertEqual(report["status"], "passed")
                self.assertEqual(len(report["responses"]), 32)


if __name__ == "__main__":
    unittest.main()
