"""Opt-in rendered Qt integration tests. No NIC, sudo or SOEM process is used.

Run with HMI_GUI_TEST=1. Under Xwayland use QT_QPA_PLATFORM=xcb and
PYOPENGL_PLATFORM=glx together. The normal launcher also supports Wayland/EGL.
"""
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch


@unittest.skipUnless(os.environ.get('HMI_GUI_TEST') == '1', 'Set HMI_GUI_TEST=1 to run rendered GUI checks')
class UIIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from main import create_application, MainWindow
        from PyQt5 import QtCore, QtTest
        cls.QtCore, cls.QtTest = QtCore, QtTest
        cls.folder = tempfile.TemporaryDirectory()
        cls.patch = patch('pose_store.POSES_STORAGE_FILE', Path(cls.folder.name) / 'poses.json')
        cls.zero_patch_main = patch('main.ZERO_OFFSETS_FILE', Path(cls.folder.name) / 'zero_offsets.json')
        cls.zero_patch_be = patch('ethercat_backend.ZERO_OFFSETS_FILE', Path(cls.folder.name) / 'zero_offsets.json')
        cls.cal_patch = patch('kinematics.CALIBRATION_FILE', Path(cls.folder.name) / 'kinematic_calibration.json')
        cls.patch.start()
        cls.zero_patch_main.start()
        cls.zero_patch_be.start()
        cls.cal_patch.start()
        import kinematics as kin
        cls._saved_cal = kin.get_kinematic_calibration()
        kin.reset_kinematic_calibration(save=False)
        cls.app = create_application([])
        cls.window = MainWindow()
        if cls.app.platformName() == 'xcb':
            cls.window.setWindowFlags(QtCore.Qt.FramelessWindowHint | QtCore.Qt.X11BypassWindowManagerHint)
        cls.window.resize(1440, 900)
        cls.window.show()
        QtTest.QTest.qWait(350)
        cls.commands = []
        cls.window.backend._send_raw = lambda command: cls.commands.append(command) or True

    @classmethod
    def tearDownClass(cls):
        cls.window.close()
        cls.cal_patch.stop()
        import kinematics as kin
        kin.apply_kinematic_calibration(cls._saved_cal, save=False)
        cls.zero_patch_be.stop()
        cls.zero_patch_main.stop()
        cls.patch.stop()
        cls.folder.cleanup()

    def setUp(self):
        from pose_store import save_poses
        self.window.backend._controller_ready = False
        self.window.backend.slave_count = 0
        self.window.control.set_robot_mode(False)
        self.window.control.slider_rpm.setValue(25)
        self.window.control.sim_angles = [0] * 6
        self.window.control._sync_target_from_current()
        self.window.control.load_target({'name': 'Joint target', 'angles': [0] * 6})
        self.window.nav.setCurrentRow(0)
        self.window.resize(1440, 900)
        save_poses([{'name': 'Home', 'angles': [0] * 6, 'source': 'URDF reference'}])
        self.window._poses_changed()
        self.window.refresh()
        self.commands.clear()

    def test_edit_load_solve_and_preview_never_send_motion(self):
        from kinematics import forward_kinematics
        page = self.window.control
        page.joint_spinboxes[0].setValue(20)
        self.assertEqual(page.sim_angles, [0] * 6)
        page.load_target({'name': 'Precise target', 'angles': [0.123456, -20, -30, 10, -40, 15]})
        self.assertEqual(page.target_angles()[0], 0.123456)
        page.start_preview()
        page._preview_start -= 3
        page._animate_preview()
        self.assertAlmostEqual(page.sim_angles[0], 0.123456)
        position, _ = forward_kinematics(page.sim_angles)
        page._sync_target_from_current()
        page.sp_x.setValue(position[0] + 1)
        page._execute_ik_move()
        self.assertEqual(page.target_name, 'Cartesian target')
        self.assertEqual(self.commands, [])
        self.assertFalse(page.btn_execute.isEnabled())

    def test_joint_controls_survive_all_pages_and_camera_presets(self):
        for row in range(4):
            self.window.nav.setCurrentRow(row)
            self.window.refresh()
            self.assertEqual(self.window.stack.currentIndex(), row)
        self.window.nav.setCurrentRow(0)
        robot = self.window.control.robot_3d
        self.assertEqual(robot.mesh_errors, [])
        self.assertEqual(len(robot.mesh_items), 7)
        self.assertTrue(all(item is not None for item in robot.mesh_items))
        for camera in (robot.front_camera, robot.top_camera, robot.side_camera, robot.reset_camera):
            camera()
            self.QtTest.QTest.qWait(20)
        from PyQt5 import QtGui
        before = QtGui.QVector3D(robot.view.opts['center'])
        robot.view.mousePos = self.QtCore.QPointF(100, 100)
        move = QtGui.QMouseEvent(self.QtCore.QEvent.MouseMove, self.QtCore.QPointF(120, 110),
                                self.QtCore.Qt.NoButton, self.QtCore.Qt.RightButton, self.QtCore.Qt.NoModifier)
        robot.view.mouseMoveEvent(move)
        self.assertNotEqual(robot.view.opts['center'], before)
        robot.reset_camera()
        self.window.control._micro_step_joint(1, 1)
        self.assertEqual(self.window.control.sim_angles[1], 1)
        self.window.control._release_jog()
        self.assertEqual(self.commands, [])

    def test_robot_mode_does_not_invent_measured_values(self):
        page = self.window.control
        page.set_robot_mode(True)
        self.window.refresh()
        self.assertIsNone(page.current_angles())
        self.assertFalse(page.btn_execute.isEnabled())
        self.assertFalse(page.btn_save_pose.isEnabled())
        self.assertTrue(all(lbl.text() == '—' for lbl in page.joint_angle_labels))
        self.assertIn('NO REFERENCED FEEDBACK', page.robot_3d.source)

    def test_start_is_available_before_enable_and_shows_block_reason(self):
        from test_backend import connected_backend, packet
        backend = connected_backend(1)
        backend._parse('MOTION_STATE: state=STANDBY busy=0 request=0 reason=none')
        backend._parse(packet(count=1, status=0x40))
        page = self.window.control
        with patch.object(page, 'backend', backend):
            page.set_robot_mode(True)
            page.load_target({'name': 'Selected target', 'angles': [10, 0, 0, 0, 0, 0]})
            page.update_data()
            self.assertTrue(page.btn_start.isEnabled())
            self.assertFalse(page.jog_buttons[0].isEnabled())
            self.QtTest.QTest.mouseClick(page.btn_start, self.QtCore.Qt.LeftButton)
            self.assertEqual(page.btn_start.text(), 'Starting…')
            self.assertFalse(page.btn_start.isEnabled())
            self.assertIn('START_TARGETS', backend.commands[0])
            backend.halt()
            backend._parse('STOP_ACK: state=STANDBY busy=0 request=1 reason=cancelled')
            backend.axes[0].referenced = False
            page.update_data()
            self.assertIn('zero reference', page.lbl_start_status.text())
        page.set_robot_mode(False)

    def test_start_moves_selected_target_only_with_verified_auto_brakes(self):
        from test_backend import connected_backend
        backend = connected_backend()
        page = self.window.control
        with patch.object(page, 'backend', backend):
            page.set_robot_mode(True)
            page.update_data()
            # Named pose target (e.g. Recall / Load P1..P4) executes straight-line 250 Hz CSP START_PATH on 6 axes!
            page.load_target({'name': 'Target', 'angles': [10, -15, -20, 5, -10, 30]})
            self.assertEqual(page.btn_start.text(), 'Start')
            self.assertTrue(page.btn_start.isEnabled())
            self.QtTest.QTest.mouseClick(page.btn_start, self.QtCore.Qt.LeftButton)
            self.assertEqual(len(backend.commands), 1)
            self.assertEqual(len(backend.commands[0].splitlines()), 1)
            self.assertTrue(backend.commands[0].startswith('START_PATH 1 25 6 '))
            # Manual joint spinbox edit ('Joint target') executes pure joint-space START_TARGETS.
            backend._parse('MOTION_STATE: state=ACTIVE busy=0 request=1 reason=none')
            backend.commands.clear()
            page.joint_spinboxes[0].setValue(12.0)
            page.update_data()
            self.assertEqual(page.target_name, 'Joint target')
            self.assertTrue(page.btn_start.isEnabled())
            self.QtTest.QTest.mouseClick(page.btn_start, self.QtCore.Qt.LeftButton)
            self.assertEqual(len(backend.commands), 1)
            self.assertTrue(backend.commands[0].startswith('START_TARGETS 2 25 6 '))
            backend._parse('MOTION_STATE: state=ACTIVE busy=0 request=2 reason=none')
            backend.commands.clear()
            backend.brake_auto_axes.clear()
            page.update_data()
            self.assertFalse(page.btn_start.isEnabled())
            page.execute_target()
            self.assertEqual(backend.commands, [])
        page.set_robot_mode(False)

    def test_single_motor_commissioning_and_ui_sync(self):
        from test_backend import connected_backend
        backend = connected_backend(1)
        page = self.window.control
        with patch.object(page, 'backend', backend), patch.object(self.window, 'backend', backend):
            page.set_robot_mode(True)
            page.update_data()
            self.window.refresh()
            self.assertEqual(backend.slave_count, 1)
            angles = page.current_angles()
            self.assertIsNotNone(angles)
            self.assertEqual(len(angles), 6)
            self.assertEqual(angles[0], 0.0)
            self.assertIn('1 AXIS', page.robot_3d.source)
            self.assertTrue(page.jog_buttons[0].isEnabled())
            self.assertTrue(page.jog_buttons[1].isEnabled())
            self.assertFalse(page.jog_buttons[2].isEnabled())
            self.assertTrue(page.btn_start.isEnabled())
            page._micro_step_joint(0, 1)
            self.assertEqual(len(backend.commands), 1)
            self.assertIn('STEP 1 ', backend.commands[0])
            backend.commands.clear()
            backend._parse('STOP_ACK: state=ACTIVE busy=0 request=0 reason=cancelled')
            page.load_target({'name': 'Target', 'angles': [15, 0, 0, 0, 0, 0]})
            self.QtTest.QTest.mouseClick(page.btn_start, self.QtCore.Qt.LeftButton)
            self.assertEqual(len(backend.commands), 1)
            self.assertEqual(len(backend.commands[0].strip().splitlines()), 1)
            self.assertTrue(backend.commands[0].startswith('START_TARGETS 1 25 1 '))
        page.set_robot_mode(False)

    def test_four_point_welding_sequence_and_free_drive_teach(self):
        from test_backend import connected_backend, packet
        page = self.window.control
        # Default safety gate: weld checkbox is UNCHECKED (Dry-Run) and Manual Weld is disabled.
        self.assertFalse(page.chk_weld_enable.isChecked())
        self.assertFalse(page.btn_manual_weld.isEnabled())

        def pulses_for(backend, degs):
            return [
                round(degs[i] * backend.axes[i].sign * backend.axes[i].pulses_per_deg)
                for i in range(6)
            ]

        backend = connected_backend(6)
        with patch.object(page, 'backend', backend), patch.object(self.window, 'backend', backend):
            page.set_robot_mode(True)
            page.update_data()
            # Manual Weld test in STANDBY requires Aktifkan Las checked.
            self.assertFalse(page.btn_manual_weld.isEnabled())
            page.chk_weld_enable.setChecked(True)
            self.assertTrue(page.btn_manual_weld.isEnabled())
            self.assertTrue(page.toggle_manual_weld())
            self.assertEqual(backend.commands[-1], 'WELD 1\n')
            self.assertTrue(backend.weld_active)
            # Unchecking Aktifkan Las immediately forces J6 DO1 OFF (Dry-Run safe).
            page.chk_weld_enable.setChecked(False)
            self.assertEqual(backend.commands[-1], 'WELD 0\n')
            self.assertFalse(backend.weld_active)
            self.assertFalse(page.btn_manual_weld.isEnabled())

            # Enable Free-Drive to pull arm by hand to 4 points
            self.assertTrue(page.btn_free_drive.isEnabled())
            page.toggle_free_drive()
            self.assertEqual(backend.commands[-1], 'FREE_DRIVE 1\n')
            backend._parse('MOTION_STATE: state=FREE_DRIVE busy=0 request=0 reason=none')
            # Capture P1..P4 close enough so P2->P3 MoveL uses single straight step for deterministic assertions
            pts = [
                [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [2.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [3.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            ]
            for idx, degs in enumerate(pts):
                backend._parse(packet(pulses_for(backend, degs), count=6, status=0x0427))
                self.assertTrue(page.capture_weld_point(idx))
            self.assertTrue(page.all_weld_points_ready())
            page.sp_weld_dwell.setValue(0.0)
            page.sp_weld_off_dwell.setValue(0.0)
            page.sp_weld_rpm.setValue(15)

            # 1) Dry-Run (chk_weld_enable UNCHECKED): full path executes without ever sending WELD 1!
            backend.commands.clear()
            self.assertTrue(page.start_weld_sequence())
            self.assertNotIn('WELD 1\n', backend.commands)
            backend._parse('MOTION_STATE: state=ACTIVE busy=0 request=1 reason=none')
            backend._parse(packet(pulses_for(backend, pts[0]), count=6, status=0x0427))
            page.update_data()  # P1 -> launch P2
            backend._parse('MOTION_STATE: state=ACTIVE busy=0 request=2 reason=none')
            backend._parse(packet(pulses_for(backend, pts[1]), count=6, status=0x0427))
            page.update_data()  # arrive P2 -> Dry-Run dwell (NO WELD 1!)
            self.assertNotIn('WELD 1\n', backend.commands)
            page.update_data()  # launch P2 -> P3
            self.assertNotIn('WELD 1\n', backend.commands)
            page.stop_motion('test')

            # 2) Armed Weld (chk_weld_enable CHECKED): P2 sends WELD 1 (J6 DO1), survives BRAKE_WAIT, P3 sends WELD 0!
            page.chk_weld_enable.setChecked(True)
            backend._parse('MOTION_STATE: state=ACTIVE busy=0 request=3 reason=none')
            backend.commands.clear()
            self.assertTrue(page.start_weld_sequence())
            req_p1 = page._weld_seq_request_id
            self.assertTrue(any(c.startswith(f'START_TARGETS {req_p1} 25 6 ') for c in backend.commands))
            backend._parse(f'MOTION_STATE: state=ACTIVE busy=0 request={req_p1} reason=none')
            backend._parse(packet(pulses_for(backend, pts[0]), count=6, status=0x0427))
            page.update_data()  # arrive P1 -> launch P2
            req_p2 = page._weld_seq_request_id
            backend._parse(f'MOTION_STATE: state=ACTIVE busy=0 request={req_p2} reason=none')
            backend._parse(packet(pulses_for(backend, pts[1]), count=6, status=0x0427))
            page.update_data()  # arrive P2 -> WELD 1 ON
            self.assertIn('WELD 1\n', backend.commands)
            self.assertTrue(backend.weld_active)
            page.update_data()  # launch P2 -> P3 via 250 Hz CSP START_PATH (15 RPM)
            req_p3 = page._weld_seq_request_id
            self.assertTrue(page._weld_seq_using_csp)
            self.assertTrue(any(c.startswith(f'START_PATH {req_p3} 15 6 ') for c in backend.commands))
            # Simulate P2->P3 BRAKE_WAIT re-arm -> weld_active stays ON!
            backend._parse(f'MOTION_STATE: state=BRAKE_WAIT busy=1 request={req_p3} reason=none')
            self.assertTrue(backend.weld_active)
            # CSP finishes -> ACTIVE busy=0 even with status=0x0237 (bit 10 target_reached=0) -> WELD 0 fires cleanly!
            final_wp = page._weld_hw_waypoints[-1]
            backend._parse(f'MOTION_STATE: state=ACTIVE busy=0 request={req_p3} reason=none')
            backend._parse(packet(pulses_for(backend, final_wp), count=6, status=0x0237))
            page.update_data()
            self.assertEqual(backend.commands[-1], 'WELD 0\n')
            self.assertFalse(backend.weld_active)
            page.stop_motion('test')

        # 3) Armed Weld with fewer than 6 drives must reject cleanly (J6 required).
        backend2 = connected_backend(2)
        with patch.object(page, 'backend', backend2), patch.object(self.window, 'backend', backend2):
            page.set_robot_mode(True)
            page.chk_weld_enable.setChecked(True)
            page.update_data()
            self.assertFalse(page.start_weld_sequence())
            self.assertIn('J6', page.lbl_ik_feedback.text())
        page.chk_weld_enable.setChecked(False)
        page.set_robot_mode(False)

    def test_go_to_zero_button_moves_robot_to_saved_zero_and_animates_in_sim(self):
        from test_backend import connected_backend, packet
        page = self.window.control
        # Simulation mode: animates preview to [0]*6 without commanding hardware.
        page.set_robot_mode(False)
        page.sim_angles = [15.0, -20.0, 10.0, 5.0, -10.0, 25.0]
        page.update_data()
        self.assertTrue(page.btn_go_zero.isEnabled())
        self.QtTest.QTest.mouseClick(page.btn_go_zero, self.QtCore.Qt.LeftButton)
        self.assertEqual(page.target_angles(), [0.0] * 6)
        self.assertTrue(page.preview_timer.isActive())
        page.stop_preview()
        self.assertEqual(self.commands, [])

        # Robot mode: moves connected axes to exact saved zero offsets.
        backend = connected_backend(5)
        saved = [-319024, -2736490, -1372984, 139184, -147785]
        for idx, off in enumerate(saved):
            backend.axes[idx].offset = off
            backend.axes[idx].referenced = True
        backend._parse('MOTION_STATE: state=STANDBY busy=0 request=0 reason=none')
        backend._parse(packet([saved[0] + 10000] + saved[1:] + [0], count=5, status=0x250, wkc=15).replace('expected_wkc=18', 'expected_wkc=15'))
        with patch.object(page, 'backend', backend), patch.object(self.window, 'backend', backend):
            page.set_robot_mode(True)
            page.update_data()
            self.assertTrue(page.btn_go_zero.isEnabled())
            self.QtTest.QTest.mouseClick(page.btn_go_zero, self.QtCore.Qt.LeftButton)
            self.assertEqual(page.target_angles(), [0.0] * 6)
            self.assertEqual(backend.commands[-1], 'START_TARGETS 1 25 5 -319024 -2736490 -1372984 139184 -147785\n')
        page.set_robot_mode(False)

    def test_simulation_rpm_and_dwell_seconds_match_physical_gear_ratios(self):
        page = self.window.control
        page.set_robot_mode(False)
        # J1 gear ratio = 105 -> deg/s = 120 * rpm / 105
        # At 35 RPM, J1 moves at 120 * 35 / 105 = 40.0 deg/s (so 40 deg takes 1.0 s)
        # At 70 RPM, J1 moves at 120 * 70 / 105 = 80.0 deg/s (so 40 deg takes 0.5 s)
        self.assertAlmostEqual(page._estimate_move_seconds([0] * 6, [40, 0, 0, 0, 0, 0], 35), 1.0, places=4)
        self.assertAlmostEqual(page._estimate_move_seconds([0] * 6, [40, 0, 0, 0, 0, 0], 70), 0.5, places=4)
        # Verify 4-point simulation respects live RPM and live dwell seconds (sp_weld_dwell)
        page.weld_points = [
            [40.0, 0, 0, 0, 0, 0],   # P1: 40 deg on J1 (1.0s at 35 RPM)
            [80.0, 0, 0, 0, 0, 0],   # P2: 80 deg on J1 (+1.0s at 35 RPM)
            [120.0, 0, 0, 0, 0, 0],  # P3: 120 deg on J1 (+2.0s at 17.5 RPM)
            [0.0, 0, 0, 0, 0, 0],    # P4: 0 deg on J1
        ]
        page.sim_angles = [0.0] * 6
        page.slider_rpm.setValue(35)
        page.sp_weld_rpm.setValue(18)
        page.sp_weld_dwell.setValue(2.5)
        page.sp_weld_off_dwell.setValue(1.0)
        # First verify Dry-Run (chk_weld_enable unchecked): dwell & path run with weld OFF.
        page.chk_weld_enable.setChecked(False)
        page.preview_weld_sequence()
        page._preview_start -= 2.5
        page._animate_preview()
        self.assertEqual(page._weld_preview_stage, 2)
        self.assertFalse(page._sim_weld_active)
        self.assertIn('DRY-RUN', page.lbl_weld_io.text())
        page.stop_preview()

        # Now arm weld (chk_weld_enable checked) and verify live RPM + dwell + ON indicator.
        page.sim_angles = [0.0] * 6
        page.chk_weld_enable.setChecked(True)
        page.preview_weld_sequence()
        # Advance 1.5s -> finishes P1 (1.0s) and is halfway to P2 (60.0 deg)
        page._preview_start -= 1.5
        page._animate_preview()
        self.assertEqual(page._weld_preview_stage, 1)
        self.assertAlmostEqual(page.sim_angles[0], 60.0, places=1)
        self.assertFalse(page._sim_weld_active)
        # Advance another 1.0s (total 2.5s) -> arrives at P2 (2.0s) and is 0.5s into the 2.5s P2 weld dwell
        page._preview_start -= 1.0
        page._animate_preview()
        self.assertEqual(page._weld_preview_stage, 2)
        self.assertAlmostEqual(page.sim_angles[0], 80.0, places=1)
        self.assertTrue(page._sim_weld_active)
        self.assertIn('ON (24V ACTIVE)', page.lbl_weld_io.text())
        # Still in dwell after another 1.5s (2.0s < 2.5s dwell)
        page._preview_start -= 1.5
        page._animate_preview()
        self.assertEqual(page._weld_preview_stage, 2)
        self.assertAlmostEqual(page.sim_angles[0], 80.0, places=1)
        # Pass the remaining 0.6s of dwell -> enters stage 3 (welding move P2->P3 with weld still ON)
        page._preview_start -= 0.6
        page._animate_preview()
        self.assertEqual(page._weld_preview_stage, 3)
        self.assertTrue(page._sim_weld_active)
        page.stop_preview()
        page.chk_weld_enable.setChecked(False)
        page.slider_rpm.setValue(25)

    def test_save_dialog_and_recall_load_without_motion(self):
        from ui_components import SavePoseDialog, RecallPoseDialog
        from kinematics import forward_kinematics
        from pose_store import load_saved_poses
        angles = [20, -35, -50, 40, -25, 60]
        position, rpy = forward_kinematics(angles)
        dialog = SavePoseDialog(angles, position, rpy, self.window)
        self.assertFalse(dialog.btn_save.isEnabled())
        dialog.txt_name.setText('Inspection high')
        dialog._do_save()
        self.assertEqual(dialog.result(), dialog.Accepted)
        self.assertEqual(load_saved_poses()[-1]['angles'], angles)
        recall = RecallPoseDialog(self.window)
        recall.pose_selected.connect(self.window.control.load_target)
        recall.search.setText('Inspection')
        self.assertEqual(recall.list.count(), 1)
        recall._choose(False)
        self.assertEqual(self.window.control.target_angles(), angles)
        self.assertEqual(self.commands, [])

    def test_rendered_layout_and_snapshots(self):
        from ui_components import SavePoseDialog, RecallPoseDialog
        from kinematics import forward_kinematics
        output = os.environ.get('HMI_TEST_SNAPSHOT_DIR')
        self.window.control.robot_3d.reset_camera()
        self.QtTest.QTest.qWait(100)
        page = self.window.control
        self.assertGreaterEqual(page.robot_3d.height(), 250)
        self.assertGreaterEqual(page.robot_3d.width(), 650)
        if output:
            folder = Path(output)
            folder.mkdir(parents=True, exist_ok=True)
            self.window.grab().save(str(folder / 'verified_control.png'))
            for row, name in ((1, 'pose_library'), (2, 'diagnostics'), (3, 'system_specs')):
                self.window.nav.setCurrentRow(row)
                self.QtTest.QTest.qWait(40)
                self.window.grab().save(str(folder / f'verified_{name}.png'))
            self.window.nav.setCurrentRow(0)
            position, rpy = forward_kinematics([0] * 6)
            save = SavePoseDialog([0] * 6, position, rpy, self.window)
            save.txt_name.setText('New waypoint')
            save.show()
            self.QtTest.QTest.qWait(80)
            save.grab().save(str(folder / 'verified_save_pose.png'))
            save.reject()
            recall = RecallPoseDialog(self.window)
            recall.show()
            self.QtTest.QTest.qWait(80)
            recall.grab().save(str(folder / 'verified_recall_pose.png'))
            recall.reject()
            self.window.control._set_tab(1)
            self.QtTest.QTest.qWait(40)
            self.window.grab().save(str(folder / 'verified_cartesian.png'))
            self.window.control._set_tab(2)
            self.QtTest.QTest.qWait(40)
            self.window.grab().save(str(folder / 'verified_weld_4pt.png'))
            self.window.control._set_tab(0)
        self.window.resize(1280, 800)
        self.QtTest.QTest.qWait(80)
        self.assertTrue(all(row.height() <= 50 for row in page.joint_rows))
        if output:
            self.window.grab().save(str(Path(output) / 'verified_control_1280.png'))
        self.window.resize(1440, 900)

    def test_settings_eeprom_provision_button_state(self):
        self.window.nav.setCurrentRow(3)
        self.window.refresh()
        self.assertTrue(self.window.settings.btn_provision_eeprom.isEnabled())

        class FakeProc:
            def poll(self):
                return None

        old_proc = self.window.backend._proc
        try:
            self.window.backend._proc = FakeProc()
            self.window.refresh()
            self.assertFalse(self.window.settings.btn_provision_eeprom.isEnabled())
        finally:
            self.window.backend._proc = old_proc
            self.window.refresh()
        self.assertTrue(self.window.settings.btn_provision_eeprom.isEnabled())

    def test_settings_kinematic_calibration_ui_auto_fit_and_reset(self):
        from kinematics import get_kinematic_calibration
        self.window.nav.setCurrentRow(3)
        settings = self.window.settings
        try:
            settings.sp_fit_x_dist.setValue(150.0)
            settings.sp_fit_x_dz.setValue(-18.0)
            settings.sp_fit_y_dist.setValue(300.0)
            settings.sp_fit_y_dx.setValue(35.0)
            settings.sp_fit_z_dist.setValue(300.0)
            settings.sp_fit_z_dx.setValue(0.0)
            self.QtTest.QTest.mouseClick(settings.btn_auto_cal, self.QtCore.Qt.LeftButton)
            cal = get_kinematic_calibration()
            self.assertLess(cal['j2_zero_deg'], -2.0)
            self.assertLess(cal['delta_y_offset_mm'], -30.0)
            self.assertIn('Tersimpan', settings.lbl_cal_status.text())
            self.QtTest.QTest.mouseClick(settings.btn_reset_cal, self.QtCore.Qt.LeftButton)
            reset_cal = get_kinematic_calibration()
            self.assertEqual(reset_cal['j2_zero_deg'], 0.0)
            self.assertEqual(reset_cal['delta_y_offset_mm'], 0.0)
        finally:
            settings._on_reset_calibration()
            self.window.nav.setCurrentRow(0)

    def test_cartesian_y_move_keeps_x_and_z_constant_during_preview(self):
        from kinematics import forward_kinematics
        page = self.window.control
        page.sim_angles = [0.0] * 6
        page._sync_target_from_current()
        start_xyz, _ = forward_kinematics(page.sim_angles)
        page.sp_y.setValue(start_xyz[1] + 100.0)
        page._execute_ik_move()
        self.assertIsNotNone(page._cartesian_waypoints)
        self.assertGreaterEqual(len(page._cartesian_waypoints), 10)
        page.start_preview()
        for _ in range(15):
            if page._preview_start is None:
                break
            page._preview_start -= 0.08
            page._animate_preview()
            pos, _ = forward_kinematics(page.sim_angles)
            self.assertLess(abs(pos[0] - start_xyz[0]), 0.5)
            self.assertLess(abs(pos[2] - start_xyz[2]), 0.5)
        page.stop_preview()
        self.assertEqual(self.commands, [])

    def test_four_point_weld_p2_to_p3_moves_linearly_along_y(self):
        from kinematics import forward_kinematics, inverse_kinematics
        page = self.window.control
        q0 = [0.0] * 6
        p0, r0 = forward_kinematics(q0)
        q1 = inverse_kinematics([p0[0] + 80.0, p0[1], p0[2]], r0, q0)['q_deg']
        q2 = inverse_kinematics([p0[0] + 80.0, p0[1] + 120.0, p0[2]], r0, q1)['q_deg']
        page.weld_points = [q1, q1, q2, q0]
        page.sim_angles = list(q0)
        page.slider_rpm.setValue(50)
        page.sp_weld_rpm.setValue(50)
        page.sp_weld_dwell.setValue(0.0)
        page.sp_weld_off_dwell.setValue(0.0)
        page.preview_weld_sequence()
        self.assertGreater(len(page._weld_preview_paths[2]), 10)
        for _ in range(40):
            if page._preview_start is None:
                break
            page._preview_start -= 0.08
            page._animate_preview()
            if page._weld_preview_stage == 3:
                pos, _ = forward_kinematics(page.sim_angles)
                self.assertLess(abs(pos[0] - (p0[0] + 80.0)), 0.5)
                self.assertLess(abs(pos[2] - p0[2]), 0.5)
        page.stop_preview()
        self.assertEqual(self.commands, [])

    def test_cartesian_ik_start_sends_dense_csp_start_path(self):
        from test_backend import connected_backend, packet
        from kinematics import WELD_TORCH_TIP_OFFSET_MM, forward_kinematics_transforms, pulses_to_deg
        import numpy as np
        page = self.window.control
        # Constrain Roll / Pitch / Yaw must be ON by default so the 202 mm welding torch tip never curves!
        self.assertTrue(page.chk_orientation.isChecked())
        backend = connected_backend(6)
        backend.tare_all()
        backend._parse('MOTION_STATE: state=STANDBY busy=0 request=0 reason=none')
        backend._parse(packet([0] * 6, count=6, status=0x0250))
        with patch.object(page, 'backend', backend), patch.object(self.window, 'backend', backend):
            page.set_robot_mode(True)
            page.update_data()
            page._sync_target_from_current()
            ts0, start_xyz, _ = forward_kinematics_transforms([0.0] * 6)
            d_torch = np.asarray(WELD_TORCH_TIP_OFFSET_MM, dtype=float)
            tip0 = np.asarray(start_xyz) + np.asarray(ts0[-1])[:3, :3] @ d_torch
            page.sp_y.setValue(start_xyz[1] + 100.0)
            page._execute_ik_move()
            self.assertIsNotNone(page._cartesian_waypoints)
            wp_count = len(page._cartesian_waypoints)
            self.assertGreaterEqual(wp_count, 40)  # 100 mm / 2.5 mm = 40 dense waypoints
            backend.commands.clear()
            page.slider_rpm.setValue(120)
            page.execute_target()
            path_cmds = [c for c in backend.commands if c.startswith('START_PATH ')]
            self.assertEqual(len(path_cmds), 1)
            tokens = path_cmds[0].strip().split()
            self.assertEqual(tokens[2:5], ['120', '6', str(wp_count)])
            self.assertEqual(len(tokens), 5 + 6 * wp_count)
            # Verify decoded pulse waypoints keep physical torch tip X and Z constant within 0.05 mm!
            for w in range(wp_count):
                raw_wp = [int(tokens[5 + 6 * w + i]) for i in range(6)]
                q_wp = pulses_to_deg(raw_wp)
                ts_w, fl_w, _ = forward_kinematics_transforms(q_wp)
                tip_w = np.asarray(fl_w) + np.asarray(ts_w[-1])[:3, :3] @ d_torch
                self.assertLess(abs(float(tip_w[0] - tip0[0])), 0.05)
                self.assertLess(abs(float(tip_w[2] - tip0[2])), 0.05)
        page.set_robot_mode(False)


if __name__ == '__main__':
    unittest.main()
