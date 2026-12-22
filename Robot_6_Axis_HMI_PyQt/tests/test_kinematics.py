"""Independent geometry / precision regressions. No Qt or hardware access."""
import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from kinematics import (JOINT_LIMITS, JOINT_SIGNS, PULSES_PER_DEG, forward_kinematics,
                        forward_kinematics_transforms, compute_jacobian,
                        inverse_kinematics, matrix_to_rpy, rpy_to_matrix,
                        deg_to_pulses, pulses_to_deg, clamp_angles_rad)
from robot_model import URDF_PATH, load_model, load_visual_mesh


def manual_origin(node):
    xyz = [float(value) for value in node.get('xyz', '0 0 0').split()]
    r, p, y = [float(value) for value in node.get('rpy', '0 0 0').split()]
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    result = np.eye(4)
    result[:3, :3], result[:3, 3] = rz @ ry @ rx, xyz
    return result


class KinematicsTests(unittest.TestCase):
    def setUp(self):
        import kinematics as kin
        self._saved_cal = kin.get_kinematic_calibration()
        kin.reset_kinematic_calibration(save=False)

    def tearDown(self):
        import kinematics as kin
        kin.apply_kinematic_calibration(self._saved_cal, save=False)

    def test_fk_matches_independent_urdf_composition(self):
        root = ET.parse(URDF_PATH).getroot()
        by_parent = {j.find('parent').get('link'): j for j in root.findall('joint')}
        rng = np.random.default_rng(24)
        for _ in range(12):
            angles = [rng.uniform(l[2], l[3]) for l in JOINT_LIMITS]
            actual, _, _ = forward_kinematics_transforms(angles)
            transform, link = np.eye(4), 'base_link'
            for i, angle in enumerate(angles):
                joint = by_parent[link]
                radians = math.radians(angle)
                rotation = np.eye(4)
                rotation[:2, :2] = [[math.cos(radians), -math.sin(radians)], [math.sin(radians), math.cos(radians)]]
                transform = transform @ manual_origin(joint.find('origin')) @ rotation
                np.testing.assert_allclose(actual[i + 1], transform, atol=1e-12)
                link = joint.find('child').get('link')

    def test_rpy_roundtrip_and_rotations_are_orthonormal(self):
        for angles in ([20, -30, 70], [-175, 23, 159], [30, 90, 40], [180, 0, 0]):
            matrix = np.array(rpy_to_matrix(*angles))
            np.testing.assert_allclose(rpy_to_matrix(*matrix_to_rpy(matrix)), matrix, atol=1e-12)
        for transform in forward_kinematics_transforms([12, -20, -40, 32, -70, 110])[0]:
            rotation = np.array(transform)[:3, :3]
            np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-12)
            self.assertAlmostEqual(np.linalg.det(rotation), 1, places=12)

    def test_geometric_jacobian_matches_finite_difference(self):
        angles = np.radians([15, -25, -45, 20, -60, 35])
        jacobian, _, transform = compute_jacobian(angles)
        transform = np.array(transform)
        h = 1e-7
        for index in range(6):
            delta = np.zeros(6)
            delta[index] = h
            _, plus_p, plus_t = compute_jacobian(angles + delta)
            _, minus_p, _ = compute_jacobian(angles - delta)
            np.testing.assert_allclose(np.asarray(jacobian)[:3, index], (np.array(plus_p) - minus_p) / (2 * h), atol=2e-8)
            rotvec = Rotation.from_matrix(np.array(plus_t)[:3, :3] @ transform[:3, :3].T).as_rotvec() / h
            np.testing.assert_allclose(np.asarray(jacobian)[3:, index], rotvec, atol=2e-8)

    def test_ik_reachable_targets_meet_tolerance_with_orientation(self):
        rng = np.random.default_rng(42)
        for with_orientation in (False, True):
            for _ in range(20):
                angles = np.array([rng.uniform(l[2] + 10, l[3] - 10) for l in JOINT_LIMITS])
                position, rpy = forward_kinematics(angles)
                seed = np.clip(angles + rng.normal(0, 5, 6), [l[2] for l in JOINT_LIMITS], [l[3] for l in JOINT_LIMITS])
                result = inverse_kinematics(position, rpy if with_orientation else None, seed)
                self.assertTrue(result['success'], result)
                actual, orientation = forward_kinematics(result['q_deg'])
                self.assertLess(np.linalg.norm(np.array(actual) - position), 0.1)
                for angle, limit in zip(result['q_deg'], JOINT_LIMITS):
                    self.assertTrue(limit[2] - 1e-9 <= angle <= limit[3] + 1e-9)
                if with_orientation:
                    error = Rotation.from_matrix(np.array(rpy_to_matrix(*rpy)) @ np.array(rpy_to_matrix(*orientation)).T).magnitude()
                    self.assertLess(math.degrees(error), 0.5)

    def test_180_degree_orientation_is_not_false_success(self):
        position, rpy = forward_kinematics([0] * 6)
        rotation = Rotation.from_rotvec([math.pi, 0, 0]).as_matrix() @ np.array(rpy_to_matrix(*rpy))
        result = inverse_kinematics(position, matrix_to_rpy(rotation), [0] * 6, max_iterations=1)
        self.assertFalse(result['success'])
        self.assertGreater(result['rot_error_deg'], 100)

    def test_unreachable_target_and_short_budget_fail_strictly(self):
        self.assertFalse(inverse_kinematics([10000, 10000, 10000])['success'])
        position, _ = forward_kinematics([0] * 6)
        result = inverse_kinematics(np.array(position) + [0.4, 0, 0], max_iterations=1, damping=100)
        self.assertFalse(result['success'])

    def test_pulse_ratios_roundtrip_and_no_joint_wrapping(self):
        q = [179, 75, -100, -170, -150, 90]
        np.testing.assert_allclose(pulses_to_deg(deg_to_pulses(q)), q, atol=max(0.5 / p for p in PULSES_PER_DEG))
        clamped = np.degrees(clamp_angles_rad(np.radians([181, -101, 56, -181, 20, 190])))
        np.testing.assert_allclose(clamped, [180, JOINT_LIMITS[1][2], JOINT_LIMITS[2][3], -180, JOINT_LIMITS[4][3], 180])
        with self.assertRaises(ValueError):
            forward_kinematics([math.nan] * 6)

    def test_joint_signs_j2_to_j5_reversed(self):
        self.assertEqual(JOINT_SIGNS, [1, -1, -1, -1, -1, 1])
        q = [15, 25, 10, 40, 12, 90]
        pulses = deg_to_pulses(q)
        self.assertGreater(pulses[0], 0)
        self.assertLess(pulses[1], 0)
        self.assertLess(pulses[2], 0)
        self.assertLess(pulses[3], 0)
        self.assertLess(pulses[4], 0)
        self.assertGreater(pulses[5], 0)
        np.testing.assert_allclose(pulses_to_deg(pulses), q, atol=max(0.5 / p for p in PULSES_PER_DEG))

    def test_original_meshes_have_full_triangle_geometry_and_normals(self):
        joints, visuals = load_model()
        self.assertEqual(len(joints), 6)
        self.assertEqual(len(visuals), 7)
        total = 0
        for spec in visuals:
            self.assertEqual(spec.path.suffix, '.dae')
            vertices, normals = load_visual_mesh(spec.path)
            self.assertEqual(vertices.shape, normals.shape)
            self.assertGreater(len(vertices), 5000)
            self.assertTrue(np.isfinite(vertices).all())
            np.testing.assert_allclose(np.linalg.norm(normals, axis=2), 1, atol=2e-6)
            total += len(vertices)
        self.assertEqual(total, 378803)

    def test_linear_cartesian_path_keeps_unchanged_axes_constant(self):
        from kinematics import plan_linear_cartesian_path
        start_q = [0.0] * 6
        start_xyz, start_rpy = forward_kinematics(start_q)
        target_xyz = [start_xyz[0], start_xyz[1] + 150.0, start_xyz[2]]
        plan = plan_linear_cartesian_path(start_q, target_xyz, start_rpy, step_mm=5.0)
        self.assertTrue(plan['success'])
        self.assertGreaterEqual(len(plan['waypoints']), 20)
        for wp in plan['waypoints']:
            pos, _ = forward_kinematics(wp)
            self.assertLess(abs(pos[0] - start_xyz[0]), 0.15)
            self.assertLess(abs(pos[2] - start_xyz[2]), 0.15)
        end_pos, _ = forward_kinematics(plan['q_deg'])
        self.assertLess(abs(end_pos[1] - target_xyz[1]), 0.15)

    def test_xyz_and_torch_tip_compensated_movel_stay_under_0_05mm(self):
        from kinematics import (
            WELD_TORCH_TIP_OFFSET_MM, forward_kinematics_transforms, plan_linear_cartesian_path,
        )
        d_torch = np.asarray(WELD_TORCH_TIP_OFFSET_MM, dtype=float)

        def flange_and_tip(q):
            ts, fl, rpy = forward_kinematics_transforms(q)
            rot = np.asarray(ts[-1])[:3, :3]
            fl_arr = np.asarray(fl, dtype=float)
            return fl_arr, fl_arr + rot @ d_torch, rpy

        q0 = [-3.46, -34.52, -5.84, -2.21, -16.74, 0.0]
        fl0, tip0, rpy0 = flange_and_tip(q0)

        # 1) Pure X, Pure Y, Pure Z with locked orientation: BOTH flange and 202mm torch tip < 0.05 mm!
        for delta in ([250.0, 0.0, 0.0], [0.0, 400.0, 0.0], [0.0, 0.0, 250.0]):
            target = (fl0 + np.asarray(delta)).tolist()
            plan = plan_linear_cartesian_path(q0, target, rpy0, step_mm=2.5, max_steps=400)
            self.assertTrue(plan['success'])
            unit = np.asarray(delta) / np.linalg.norm(delta)
            for wp in plan['waypoints']:
                fl, tip, _ = flange_and_tip(wp)
                fl_perp = (fl - fl0) - np.dot(fl - fl0, unit) * unit
                tip_perp = (tip - tip0) - np.dot(tip - tip0, unit) * unit
                self.assertLess(float(np.linalg.norm(fl_perp)), 0.05)
                self.assertLess(float(np.linalg.norm(tip_perp)), 0.05)

        # 2) Point-to-point between two poses with 20 deg orientation change: tool_offset_mm keeps torch tip straight!
        q1 = [22.03, -43.73, -17.85, -9.61, -26.45, 0.0]
        fl1, tip1, rpy1 = flange_and_tip(q1)
        plan_tip = plan_linear_cartesian_path(
            q0, fl1.tolist(), rpy1, step_mm=2.5, max_steps=400, tool_offset_mm=WELD_TORCH_TIP_OFFSET_MM
        )
        self.assertTrue(plan_tip['success'])
        chord = tip1 - tip0
        chord_unit = chord / np.linalg.norm(chord)
        for wp in plan_tip['waypoints']:
            _, tip, _ = flange_and_tip(wp)
            tip_perp = (tip - tip0) - np.dot(tip - tip0, chord_unit) * chord_unit
            self.assertLess(float(np.linalg.norm(tip_perp)), 0.05)

    def test_kinematic_calibration_persistence_and_xyz_auto_fit(self):
        import tempfile
        from unittest.mock import patch
        import kinematics as kin

        with tempfile.TemporaryDirectory() as folder:
            cal_path = Path(folder) / 'kinematic_calibration.json'
            with patch.object(kin, 'CALIBRATION_FILE', cal_path):
                try:
                    kin.reset_kinematic_calibration(save=False)
                    # Simulate a physically modified robot: J2 -8 deg, J3 -7 deg, Y offset -120 mm, L2 +20 mm, L3 -15 mm
                    true_cal = {
                        'j2_zero_deg': -8.0, 'j3_zero_deg': -7.0, 'j5_zero_deg': 0.0,
                        'delta_l2_mm': 20.0, 'delta_l3_mm': -15.0, 'delta_y_offset_mm': -120.0,
                    }
                    true_origins = kin._build_calibrated_origins(true_cal)
                    true_zoff = [0.0, math.radians(-8.0), math.radians(-7.0), 0.0, 0.0, 0.0]

                    def real_fk(q_deg):
                        ts, _, _ = kin._chain_with(np.radians(q_deg), true_origins, true_zoff)
                        return ts[-1][:3, 3] * 1000.0

                    q0 = [0.0, -20.0, 5.0, 0.0, -15.0, 0.0]
                    p0, r0 = forward_kinematics(q0)
                    qx1 = inverse_kinematics([p0[0] + 150, p0[1], p0[2]], r0, q0)['q_deg']
                    qy1 = inverse_kinematics([p0[0], p0[1] + 300, p0[2]], r0, q0)['q_deg']
                    qz1 = inverse_kinematics([p0[0], p0[1], p0[2] + 300], r0, q0)['q_deg']
                    rp0 = real_fk(q0)
                    before_x_dz = float(real_fk(qx1)[2] - rp0[2])
                    before_y_dx = float(real_fk(qy1)[0] - rp0[0])
                    before_z_dx = float(real_fk(qz1)[0] - rp0[0])
                    self.assertLess(before_x_dz, -15.0)
                    self.assertGreater(before_y_dx, 25.0)

                    fit = kin.fit_calibration_from_xyz_deviations(
                        150.0, before_x_dz, 300.0, before_y_dx, 300.0, before_z_dx, ref_angles_deg=q0
                    )
                    self.assertTrue(fit['success'])
                    self.assertLess(fit['residual_mm'], 0.5)
                    kin.apply_kinematic_calibration(fit['calibration'], save=True)
                    self.assertTrue(cal_path.exists())
                    # Reload from disk and verify roundtrip
                    kin.reset_kinematic_calibration(save=False)
                    reloaded = kin.load_kinematic_calibration()
                    self.assertAlmostEqual(reloaded['delta_y_offset_mm'], fit['calibration']['delta_y_offset_mm'], places=2)

                    # Re-plan X, Y, Z with calibrated IK and measure on the SAME modified physical robot!
                    cp0, cr0 = forward_kinematics(q0)
                    qx1_new = inverse_kinematics([cp0[0] + 150, cp0[1], cp0[2]], cr0, q0)['q_deg']
                    qy1_new = inverse_kinematics([cp0[0], cp0[1] + 300, cp0[2]], cr0, q0)['q_deg']
                    qz1_new = inverse_kinematics([cp0[0], cp0[1], cp0[2] + 300], cr0, q0)['q_deg']
                    self.assertLess(abs(float(real_fk(qx1_new)[2] - rp0[2])), 2.0)
                    self.assertLess(abs(float(real_fk(qy1_new)[0] - rp0[0])), 3.0)
                    self.assertLess(abs(float(real_fk(qz1_new)[0] - rp0[0])), 1.5)

                    # X-only auto-fit preserves existing delta_y_offset_mm and keeps Z vertical.
                    kin.reset_kinematic_calibration(save=False)
                    fit_x = kin.fit_calibration_from_xyz_deviations(
                        100.0, -20.0, 100.0, 0.0, 100.0, 0.0, ref_angles_deg=q0
                    )
                    self.assertTrue(fit_x['success'])
                    self.assertEqual(fit_x['calibration']['delta_y_offset_mm'], 0.0)
                    self.assertLess(fit_x['calibration']['j2_zero_deg'], -5.0)
                    self.assertLess(fit_x['calibration']['j3_zero_deg'], -5.0)
                finally:
                    kin.reset_kinematic_calibration(save=False)

    def test_xy_distance_calibration_recovers_j2_j3_j5_zero_offsets(self):
        import kinematics as kin
        torch = np.asarray(kin.WELD_TORCH_TIP_OFFSET_MM, dtype=float)
        # Start from old (-12, -12, 0) model while physical robot actually has (-9.2, -5.4, -25.7).
        kin.apply_kinematic_calibration(
            {'j2_zero_deg': -12.0, 'j3_zero_deg': -12.0, 'j5_zero_deg': 0.0,
             'delta_l2_mm': 0.0, 'delta_l3_mm': 0.0, 'delta_y_offset_mm': 0.0},
            save=False,
        )
        true_zoff = [0.0, math.radians(-9.2), math.radians(-5.4), 0.0, math.radians(-25.7), 0.0]
        true_origins = [j.origin.copy() for j in kin.JOINTS]

        def real_tip(q_deg):
            ts, _, _ = kin._chain_with(np.radians(q_deg), true_origins, true_zoff)
            return ts[-1][:3, 3] * 1000.0 + ts[-1][:3, :3] @ torch

        q_work = [0.0, -50.5, -5.9, -4.6, -90.8, 71.2]
        p0, r0 = forward_kinematics(q_work)
        qx = inverse_kinematics([p0[0] + 100.0, p0[1], p0[2]], r0, q_work, pos_tol_mm=0.02, rot_tol_deg=0.05)['q_deg']
        qy = inverse_kinematics([p0[0], p0[1] + 100.0, p0[2]], r0, q_work, pos_tol_mm=0.02, rot_tol_deg=0.05)['q_deg']
        t0 = real_tip(q_work)
        dx_before = real_tip(qx) - t0
        dy_before = real_tip(qy) - t0
        # Before calibration: +100X overshoots ~111 mm and +100Y undershoots ~59 mm.
        self.assertGreater(dx_before[0], 108.0)
        self.assertLess(dy_before[1], 65.0)

        fit = kin.fit_calibration_from_xy_distances(
            100.0, float(dx_before[0]), 100.0, float(dy_before[1]), q_work, x_meas_dz_mm=float(dx_before[2]),
        )
        self.assertTrue(fit['success'])
        self.assertLess(fit['residual_mm'], 0.5)
        kin.apply_kinematic_calibration(fit['calibration'], save=False)

        p0c, r0c = forward_kinematics(q_work)
        qxc = inverse_kinematics([p0c[0] + 100.0, p0c[1], p0c[2]], r0c, q_work, pos_tol_mm=0.02, rot_tol_deg=0.05)['q_deg']
        qyc = inverse_kinematics([p0c[0], p0c[1] + 100.0, p0c[2]], r0c, q_work, pos_tol_mm=0.02, rot_tol_deg=0.05)['q_deg']
        dx_after = real_tip(qxc) - t0
        dy_after = real_tip(qyc) - t0
        self.assertAlmostEqual(float(dx_after[0]), 100.0, delta=0.5)
        self.assertAlmostEqual(float(dy_after[1]), 100.0, delta=0.5)
        self.assertLess(abs(float(dx_after[2])), 0.5)
        self.assertLess(abs(float(dy_after[0])), 0.5)


if __name__ == '__main__':
    unittest.main()
