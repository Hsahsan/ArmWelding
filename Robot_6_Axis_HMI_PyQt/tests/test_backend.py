"""Protocol tests use captured-format strings and fake stdin, never the NIC."""
import math
import time
import unittest
from unittest.mock import Mock, patch
from ethercat_backend import EtherCATBackend
from kinematics import JOINT_LIMITS


def packet(positions=None, status=0x427, count=6, wkc=18):
    positions = positions or [0] * 6
    return 'TELEMETRY: ' + ' '.join(f'pos{i + 1}={positions[i]} sw{i + 1}={status:04X} torq{i + 1}={-10 + i}' for i in range(count)) + f' wkc={wkc} expected_wkc=18'


def connected_backend(count=6):
    backend = EtherCATBackend('/not-executed')
    for sid in range(1, count + 1):
        backend._parse(f'BRAKE_AUTO_CONFIG: slave={sid} do2_function=9 do2_logic=1 source=0 force=0')
    backend._parse(f'READY_FOR_CONTROL: slaves={count} rpm=25 expected_wkc=18 cycle_ns=4000000 start_protocol=2')
    backend._parse('MOTION_STATE: state=ACTIVE busy=0 request=0 reason=none')
    backend._parse(packet(count=count))
    backend.tare_all()
    backend.commands = []
    backend._send_raw = lambda command: backend.commands.append(command) or True
    return backend


class BackendTests(unittest.TestCase):
    def test_error_metadata_preserves_warning_and_unknown_old_controller_values(self):
        backend = connected_backend(2)
        backend._parse(packet([123, 456, 0, 0, 0, 0], count=2, status=0x02d0)
                       + ' err1=0000 err2=7305')
        axes = backend.get_axes()
        self.assertEqual([axis.raw_pos for axis in axes[:2]], [123, 456])
        self.assertEqual([axis.error_code for axis in axes[:2]], [0, 0x7305])
        self.assertTrue(axes[1].warning)
        self.assertFalse(axes[1].fault)
        backend._parse(packet(count=2, status=0x02d8) + ' err1=0000 err2=7305')
        self.assertTrue(backend.axes[1].fault)  # Same error family can include real faults.
        backend._parse(packet(count=2))
        self.assertIsNone(backend.axes[1].error_code)  # Absent metadata is unknown, not zero.
        backend._parse(packet(count=2, wkc=0) + ' err1=0000 err2=7305')
        self.assertIsNone(backend.axes[1].error_code)  # Invalid frame cannot supply an error value.

    def test_controller_events_are_saved_and_log_failure_does_not_open_hardware(self):
        import tempfile
        from pathlib import Path
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'runtime' / 'events.log'
            backend = EtherCATBackend('/not-executed', event_log_path=path)
            try:
                backend._log('DRIVE_DIAGNOSTIC: slave=2 sw=02D0 err=7305')
                self.assertIn('slave=2 sw=02D0 err=7305', path.read_text())
                self.assertFalse(backend.running)
            finally:
                backend._event_log_handler.close()
            blocked = Path(folder) / 'regular-file'
            blocked.write_text('not a directory')
            backend = EtherCATBackend('/not-executed', event_log_path=blocked / 'events.log')
            self.assertIn('[LOG ERROR]', backend.event_log[-1])
            self.assertFalse(backend.running)

    def test_profile_configuration_failure_is_visible_and_blocks_start(self):
        backend = connected_backend(2)
        message = 'PROFILE_CONFIG_ERROR: slave=2; PP profile write/readback failed. Enable cancelled.'
        backend._parse(message)
        self.assertEqual(backend.last_error, message)
        self.assertFalse(backend.can_start)
        self.assertFalse(backend.start_target({1: 0, 2: 1}))
        self.assertEqual(backend.commands, [])

    def test_j2_encoder_is_independent_of_torque_validity(self):
        backend = connected_backend(2)
        backend._parse(packet([111, 222, 0, 0, 0, 0], count=2))
        self.assertEqual([a.raw_pos for a in backend.get_axes()[:2]], [111, 222])
        self.assertFalse(backend.axes[0].torque_valid)
        self.assertFalse(backend.axes[1].torque_valid)
        backend._parse(packet([111, -98765, 0, 0, 0, 0], count=2)
                       + ' torque_valid1=0 torque_valid2=1')
        self.assertEqual(backend.axes[1].raw_pos, -98765)
        self.assertTrue(backend.axes[1].torque_valid)
        self.assertAlmostEqual(backend.axes[1].torque_pct, -0.9)
        self.assertFalse(backend.axes[0].torque_valid)

    def standby(self, count=1):
        backend = connected_backend(count)
        backend._parse('MOTION_STATE: state=STANDBY busy=0 request=0 reason=none')
        backend._parse(packet(count=count, status=0x40))
        return backend

    def test_start_from_disabled_standby_sends_atomic_absolute_target(self):
        backend = self.standby()
        self.assertTrue(backend.can_start, backend.start_block_reason)
        self.assertFalse(backend.can_jog(1))
        backend.axes[0].offset = 1000
        backend.axes[0].raw_pos = 1000
        self.assertTrue(backend.start_target({1: 10}, rpm=15))
        expected = 1000 + round(10 * backend.axes[0].pulses_per_deg)
        self.assertEqual(backend.commands, [f'START_TARGETS 1 15 1 {expected}\n'])
        self.assertFalse(backend.can_start)
        self.assertFalse(backend.start_target({1: 15}))
        self.assertEqual(len(backend.commands), 1)
        backend._parse('MOTION_STATE: state=ENABLING busy=1 request=1 reason=none')
        self.assertEqual(backend.pending_start, 1)
        backend._parse('MOTION_STATE: state=BRAKE_WAIT busy=1 request=1 reason=none')
        self.assertFalse(backend.can_jog(1))
        backend._parse('MOTION_STATE: state=ACTIVE busy=1 request=1 reason=none')
        self.assertIsNone(backend.pending_start)
        self.assertFalse(backend.can_start)  # Profile still running.
        backend._parse(packet(count=1))
        backend._parse('MOTION_STATE: state=ACTIVE busy=0 request=1 reason=none')
        self.assertTrue(backend.can_start)
        self.assertTrue(backend.can_jog(1))

    def test_stop_cancels_pending_start_and_requires_ack_before_restart(self):
        backend = self.standby()
        self.assertTrue(backend.start_target({1: 10}))
        backend.halt()
        self.assertIsNone(backend.pending_start)
        backend._parse('MOTION_STATE: state=ACTIVE busy=0 request=1 reason=none')
        self.assertFalse(backend.can_start)
        backend._parse('STOP_ACK: state=STOPPING busy=1 request=1 reason=cancelled')
        self.assertFalse(backend.can_start)
        backend._parse('MOTION_STATE: state=STANDBY busy=0 request=1 reason=cancelled')
        self.assertTrue(backend.can_start)
        self.assertTrue(backend.start_target({1: 20}))
        backend._parse('MOTION_STATE: state=STANDBY busy=0 request=1 reason=cancelled')
        self.assertEqual(backend.pending_start, 2)  # Stale ack cannot consume new request.
        backend._parse('START_REJECTED: request=2 reason=drive_fault')
        self.assertIsNone(backend.pending_start)
        self.assertIn('drive_fault', backend.last_error)
        self.assertEqual(len(backend.commands), 3)  # Exactly two Starts and a Stop.

    def test_start_validates_reference_fault_wkc_protocol_and_full_payload(self):
        backend = self.standby(3)
        for targets in ({1: 10}, {1: 0, 2: 0, 3: float('nan')}, {True: 0, 2: 0, 3: 0}):
            self.assertFalse(backend.start_target(targets))
        backend.axes[1].referenced = False
        self.assertIn('zero', backend.start_block_reason)
        backend.axes[1].referenced = True
        backend.axes[1].statusword = 0x08
        self.assertIn('fault', backend.start_block_reason)
        backend.axes[1].statusword = 0x40
        backend.wkc_actual = 17
        self.assertIn('counter', backend.start_block_reason)
        backend.wkc_actual = 18
        backend.start_protocol = 0
        self.assertIn('outdated', backend.start_block_reason)
        backend.start_protocol = 2
        backend.axes[2].received_at = time.monotonic() - 1
        self.assertFalse(backend.can_start)
        self.assertEqual(backend.commands, [])

    def test_brake_readback_required_for_every_requested_axis(self):
        backend = connected_backend()
        self.assertTrue(backend.brake_auto_ready)
        backend.brake_auto_axes.remove(2)
        self.assertFalse(backend.brake_auto_ready)
        self.assertFalse(backend.can_move)
        self.assertFalse(backend.step_deg(2, 1))
        self.assertEqual(backend.commands, [])
        backend._parse('BRAKE_AUTO_CONFIG: slave=2 do2_function=3 do2_logic=1 source=0 force=0')
        self.assertFalse(backend.can_move)
        backend._parse('BRAKE_AUTO_CONFIG: slave=2 do2_function=9 do2_logic=0 source=0 force=0')
        self.assertFalse(backend.can_move)
        backend._parse('BRAKE_AUTO_CONFIG: slave=2 do2_function=9 do2_logic=1 source=0 force=0')
        self.assertTrue(backend.can_move)
        backend._parse('BRAKE_AUTO_ERROR: slave=2 brake timing readback failed.')
        self.assertFalse(backend.can_move)
        self.assertIn('BRAKE_AUTO_ERROR', backend.last_error)

    def test_no_motion_before_connection_reference_or_enable(self):
        backend = EtherCATBackend('/not-executed')
        backend._send_raw = Mock(return_value=True)
        self.assertFalse(backend.move_to_degrees({1: 5}))
        backend._parse('READY_FOR_CONTROL: slaves=6 rpm=25 expected_wkc=18')
        self.assertFalse(backend.is_online)  # READY alone is not measured data.
        backend._parse(packet())
        self.assertFalse(backend.move_to_degrees({1: 5}))
        backend.tare_all()
        backend._parse(packet(status=0x23))
        self.assertFalse(backend.step_deg(1, 1))
        backend._send_raw.assert_not_called()

    def test_gear_ratios_and_limit_clamping_for_all_command_paths(self):
        backend = connected_backend()
        for sid in range(1, 7):
            axis = backend.axes[sid - 1]
            low_raw, high_raw = axis.raw_bounds(JOINT_LIMITS[sid - 1][2], JOINT_LIMITS[sid - 1][3])
            self.assertTrue(backend.move_to_degrees({sid: 99999}))
            command = backend.commands[-1].split()
            self.assertEqual(command[:2], ['STEP', str(sid)])
            pulses = int(command[2])
            expected_hi = high_raw if axis.sign > 0 else low_raw
            self.assertEqual(pulses, expected_hi)
            self.assertTrue(backend.step(sid, -2 ** 31))
            pulses = int(backend.commands[-1].split()[2])
            self.assertEqual(pulses, low_raw)
        self.assertTrue(backend.jog(1, '+'))
        self.assertTrue(backend.commands[-1].startswith('STEP 1 '))
        self.assertNotIn('JOG', backend.commands[-1])

    def test_rejects_missing_axes_bad_ids_nan_and_rpm(self):
        backend = connected_backend(3)
        self.assertFalse(backend.full_feedback)
        self.assertFalse(backend.can_move)
        for targets in ({4: 2}, {7: 0}, {0: 0}, {True: 2}, {1: math.nan}):
            self.assertFalse(backend.move_to_degrees(targets))
        for rpm in (0, 501, math.inf):
            self.assertFalse(backend.step(1, 100, rpm))
        self.assertFalse(backend.step(1, math.nan))
        self.assertEqual(backend.commands, [])
        self.assertTrue(backend.set_rpm(500))
        self.assertTrue(backend.step(1, 100, 500))
        self.assertEqual(backend.commands[-1], 'STEP 1 100 500\n')

    def test_actual_wkc_and_stale_packets_block_commands(self):
        backend = connected_backend()
        backend._parse(packet(wkc=17))
        self.assertEqual(backend.wkc_actual, 17)
        self.assertEqual(backend.wkc_expected, 18)
        self.assertFalse(backend.can_move)
        backend._parse(packet())
        for axis in backend.axes:
            axis.received_at = time.monotonic() - 1
        self.assertFalse(backend.is_online)
        self.assertFalse(backend.step_deg(1, 1))
        self.assertEqual(backend.commands, [])

    def test_incomplete_packet_does_not_zero_or_refresh_other_axes(self):
        backend = connected_backend()
        backend._parse(packet([101, 202, 303, 404, 505, 606]))
        before = backend.get_axes()
        backend._parse(packet([999] * 6, count=2))
        self.assertEqual([a.raw_pos for a in backend.get_axes()], [a.raw_pos for a in before])
        self.assertEqual([a.received_at for a in backend.get_axes()], [a.received_at for a in before])

    def test_snapshot_independence_and_tare_has_no_fake_rpm_jump(self):
        backend = connected_backend()
        snapshot = backend.get_axes()
        snapshot[0].raw_pos = 123456
        self.assertEqual(backend.axes[0].raw_pos, 0)
        backend.axes[0].update(700000, 0x427, 0, now=10)
        backend.axes[0].update(700000, 0x427, 0, now=11)
        backend.axes[0].received_at = time.monotonic()
        self.assertTrue(backend.tare(1))
        backend.axes[0].update(700000, 0x427, 0, now=12)
        self.assertEqual(backend.axes[0].motor_rpm, 0)
        self.assertEqual(backend.axes[0].out_deg, 0)

    def test_start_requires_explicit_brake_acknowledgement(self):
        backend = EtherCATBackend('/not-executed')
        with patch('ethercat_backend.subprocess.Popen') as popen:
            self.assertFalse(backend.start())
            popen.assert_not_called()

    def test_halt_is_available_even_with_stale_feedback(self):
        backend = connected_backend()
        backend._controller_ready = False
        self.assertTrue(backend.halt())
        self.assertEqual(backend.commands[-1], 'STOP\n')

    def test_fault_state_mask_does_not_misreport_enabled(self):
        backend = connected_backend()
        backend.axes[0].statusword = 0x000F
        self.assertFalse(backend.axes[0].enabled)
        self.assertTrue(backend.axes[0].fault)

    def test_free_drive_and_weld_relay_gates(self):
        # Fewer than 6 drives connected -> J6 (Slave 6) welding relay must be rejected.
        backend2 = self.standby(2)
        self.assertFalse(backend2.set_weld(True))
        self.assertIn('J6', backend2.last_error)

        # With 6 drives connected: manual weld allowed in STANDBY and ACTIVE, blocked in FREE_DRIVE.
        backend = self.standby(6)
        backend.tare_all()
        self.assertTrue(backend.set_weld(True))
        self.assertEqual(backend.commands[-1], 'WELD 1\n')
        self.assertTrue(backend.weld_active)
        # Starting motion from STANDBY auto-clears leftover manual weld before START_TARGETS.
        self.assertTrue(backend.start_target({i: 0.0 for i in range(1, 7)}, rpm=25))
        self.assertEqual(backend.commands[-2], 'WELD 0\n')
        self.assertTrue(backend.commands[-1].startswith('START_TARGETS 1 25 6 '))
        self.assertFalse(backend.weld_active)
        backend._parse('MOTION_STATE: state=ACTIVE busy=0 request=1 reason=none')

        # Free-Drive clears weld and rejects weld ON while active.
        self.assertTrue(backend.set_free_drive(True))
        self.assertEqual(backend.commands[-1], 'FREE_DRIVE 1\n')
        backend._parse('MOTION_STATE: state=FREE_DRIVE busy=0 request=1 reason=none')
        self.assertTrue(backend.free_drive_active)
        self.assertFalse(backend.set_weld(True))
        self.assertTrue(backend.can_start)
        self.assertTrue(backend.set_free_drive(False))
        self.assertEqual(backend.commands[-1], 'FREE_DRIVE 0\n')
        backend._parse('MOTION_STATE: state=ACTIVE busy=0 request=1 reason=none')
        self.assertFalse(backend.free_drive_active)

        # ACTIVE weld ON survives BRAKE_WAIT re-arm (P2->P3) and parses slave=6 strictly.
        self.assertTrue(backend.set_weld(True))
        self.assertEqual(backend.commands[-1], 'WELD 1\n')
        self.assertTrue(backend.weld_active)
        backend._parse('MOTION_STATE: state=BRAKE_WAIT busy=1 request=2 reason=none')
        self.assertTrue(backend.weld_active)
        backend._parse('WELD_OUTPUT: state=0 slave=1 mode=60FE force=0 mask=0x00000000 out=0x00000000')  # wrong slave ignored
        self.assertTrue(backend.weld_active)
        backend._parse('WELD_OUTPUT: state=0 slave=6 mode=60FE force=0 mask=0x00000000 out=0x00000000 do_mon=0x1C->0x1E')
        self.assertFalse(backend.weld_active)
        backend._parse('WELD_OUTPUT: state=1 slave=6 mode=60FE force=4 mask=0x00020000 out=0x00020000 do_mon=0x1E->0x1C')
        self.assertTrue(backend.weld_active)
        backend.halt()
        self.assertFalse(backend.weld_active)
        self.assertEqual(backend.commands[-1], 'STOP\n')

    def test_joint_signs_j2_to_j5_invert_feedback_targets_and_jog(self):
        backend = self.standby(6)
        self.assertEqual([a.sign for a in backend.axes], [1, -1, -1, -1, -1, 1])
        backend.tare_all()
        ppd2 = backend.axes[1].pulses_per_deg
        ppd3 = backend.axes[2].pulses_per_deg
        ppd5 = backend.axes[4].pulses_per_deg

        # Negative raw encoder motion on reversed axes (J2..J5) yields POSITIVE out_deg and out_rpm.
        backend.axes[1].offset = 1000
        backend.axes[1].update(1000, 0x427, 0, now=10)
        backend.axes[1].update(1000 - round(ppd2), 0x427, 0, now=11)
        self.assertAlmostEqual(backend.axes[1].out_deg, 1.0, places=4)
        self.assertGreater(backend.axes[1].out_rpm, 0)

        # Reset feedback to offsets for target assertions.
        backend._parse(packet([0, 1000, 0, 0, 2000, 0], status=0x427, count=6))
        backend.axes[1].offset = 1000
        backend.axes[4].offset = 2000
        backend.axes[1].update(1000, 0x427, 0)
        backend.axes[4].update(2000, 0x427, 0)
        backend._parse('MOTION_STATE: state=ACTIVE busy=0 request=0 reason=none')

        # Positive targets on J2..J5 invert sign; J1/J6 stay positive.
        self.assertTrue(backend.start_target({1: 10, 2: 20, 3: 5, 4: 8, 5: 10, 6: 15}, rpm=25))
        parts = [int(x) for x in backend.commands[-1].split()[4:]]
        self.assertEqual(parts[0], round(10 * backend.axes[0].pulses_per_deg))
        self.assertEqual(parts[1], 1000 - round(20 * ppd2))
        self.assertEqual(parts[2], -round(5 * ppd3))
        self.assertEqual(parts[4], 2000 - round(10 * ppd5))
        self.assertEqual(parts[5], round(15 * backend.axes[5].pulses_per_deg))
        backend._parse('MOTION_STATE: state=ACTIVE busy=0 request=1 reason=none')

        # Asymmetric J2 (-100..+80), J3 (-110..+55), J5 (-155..+15) bounds clamp cleanly.
        j2_lo, j2_hi = JOINT_LIMITS[1][2:4]
        j5_lo, j5_hi = JOINT_LIMITS[4][2:4]
        self.assertTrue(backend.start_target({1: 0, 2: 999, 3: 0, 4: 0, 5: 999, 6: 0}, rpm=25))
        parts_hi = [int(x) for x in backend.commands[-1].split()[4:]]
        self.assertEqual(parts_hi[1], 1000 + math.ceil(-j2_hi * ppd2))
        self.assertEqual(parts_hi[4], 2000 + math.ceil(-j5_hi * ppd5))
        backend._parse('MOTION_STATE: state=ACTIVE busy=0 request=2 reason=none')

        self.assertTrue(backend.start_target({1: 0, 2: -999, 3: 0, 4: 0, 5: -999, 6: 0}, rpm=25))
        parts_lo = [int(x) for x in backend.commands[-1].split()[4:]]
        self.assertEqual(parts_lo[1], 1000 + math.floor(-j2_lo * ppd2))
        self.assertEqual(parts_lo[4], 2000 + math.floor(-j5_lo * ppd5))
        backend._parse('MOTION_STATE: state=ACTIVE busy=0 request=3 reason=none')

        # Jog +, step_deg, and move_to_degrees emit negative deltas for J2..J5.
        self.assertTrue(backend.jog(2, '+'))
        self.assertEqual(int(backend.commands[-1].split()[2]), -round(ppd2))
        self.assertTrue(backend.step_deg(3, 5))
        self.assertEqual(int(backend.commands[-1].split()[2]), -round(5 * ppd3))
        self.assertTrue(backend.move_to_degrees({2: 12}))
        self.assertEqual(int(backend.commands[-1].split()[2]), -round(12 * ppd2))

    def test_zero_offsets_persist_restore_and_reject_out_of_limits(self):
        import json
        import tempfile
        from pathlib import Path
        with tempfile.TemporaryDirectory() as folder:
            zero_file = Path(folder) / 'zero_offsets.json'
            backend = EtherCATBackend('/not-executed', zero_offsets_path=zero_file)
            for sid in range(1, 6):
                backend._parse(f'BRAKE_AUTO_CONFIG: slave={sid} do2_function=9 do2_logic=1 source=0 force=0')
            backend._parse('READY_FOR_CONTROL: slaves=5 rpm=25 expected_wkc=15 cycle_ns=4000000 start_protocol=2')
            backend._parse('MOTION_STATE: state=STANDBY busy=0 request=0 reason=none')
            raw = [-319024, -2736490, -1372984, 139184, -147785, 0]
            backend._parse(packet(raw, count=5, status=0x250, wkc=15).replace('expected_wkc=18', 'expected_wkc=15'))
            self.assertTrue(backend.tare_all())
            saved = json.loads(zero_file.read_text(encoding='utf-8'))['offsets']
            self.assertEqual(saved, {'1': -319024, '2': -2736490, '3': -1372984, '4': 139184, '5': -147785})

            # New backend session automatically restores referenced=True when within URDF limits.
            restored = EtherCATBackend('/not-executed', zero_offsets_path=zero_file)
            restored.commands = []
            restored._send_raw = lambda cmd: restored.commands.append(cmd) or True
            for sid in range(1, 6):
                restored._parse(f'BRAKE_AUTO_CONFIG: slave={sid} do2_function=9 do2_logic=1 source=0 force=0')
            restored._parse('READY_FOR_CONTROL: slaves=5 rpm=25 expected_wkc=15 cycle_ns=4000000 start_protocol=2')
            restored._parse('MOTION_STATE: state=STANDBY busy=0 request=0 reason=none')
            # J1 moved slightly +1000 pulses from saved zero -> still valid & referenced.
            moved_raw = [-318024, -2736490, -1372984, 139184, -147785, 0]
            restored._parse(packet(moved_raw, count=5, status=0x250, wkc=15).replace('expected_wkc=18', 'expected_wkc=15'))
            self.assertTrue(all(a.referenced for a in restored.axes[:5]))
            self.assertTrue(restored.can_start, restored.start_block_reason)
            self.assertTrue(restored.start_target({1: 0, 2: 0, 3: 0, 4: 0, 5: 0}, rpm=25))
            self.assertEqual(restored.commands[-1], 'START_TARGETS 1 25 5 -319024 -2736490 -1372984 139184 -147785\n')

            # Out-of-limits jump (e.g. after Er.731 reset) refuses auto-reference.
            bad = EtherCATBackend('/not-executed', zero_offsets_path=zero_file)
            for sid in range(1, 6):
                bad._parse(f'BRAKE_AUTO_CONFIG: slave={sid} do2_function=9 do2_logic=1 source=0 force=0')
            bad._parse('READY_FOR_CONTROL: slaves=5 rpm=25 expected_wkc=15 cycle_ns=4000000 start_protocol=2')
            bad._parse('MOTION_STATE: state=STANDBY busy=0 request=0 reason=none')
            jumped = [50000000, -2736490, -1372984, 139184, -147785, 0]
            bad._parse(packet(jumped, count=5, status=0x250, wkc=15).replace('expected_wkc=18', 'expected_wkc=15'))
            self.assertFalse(bad.axes[0].referenced)
            self.assertTrue(all(a.referenced for a in bad.axes[1:5]))
            self.assertIn('zero', bad.start_block_reason)

    def test_er731_reset_invalidates_stale_saved_zero_for_reset_axis_only(self):
        import tempfile
        from pathlib import Path
        with tempfile.TemporaryDirectory() as folder:
            zero_file = Path(folder) / 'zero_offsets.json'
            zero_file.write_text('{"offsets":{"1":-319024,"2":-2736490,"3":-1372984,"4":139184,"5":-147785}}', encoding='utf-8')
            backend = EtherCATBackend('/not-executed', zero_offsets_path=zero_file)
            for sid in range(1, 6):
                backend._parse(f'BRAKE_AUTO_CONFIG: slave={sid} do2_function=9 do2_logic=1 source=0 force=0')
            backend._parse('ER731_RESET_DONE: slave=2')
            backend._parse('READY_FOR_CONTROL: slaves=5 rpm=25 expected_wkc=15 cycle_ns=4000000 start_protocol=2')
            backend._parse('MOTION_STATE: state=STANDBY busy=0 request=0 reason=none')
            raw = [-319024, 512, -1372984, 139184, -147785, 0]
            backend._parse(packet(raw, count=5, status=0x250, wkc=15).replace('expected_wkc=18', 'expected_wkc=15'))
            self.assertFalse(backend.axes[1].referenced)
            self.assertTrue(backend.axes[0].referenced)
            self.assertTrue(all(a.referenced for a in backend.axes[2:5]))
            self.assertIn('J2', backend.start_block_reason)

    def test_provision_brake_eeprom_requires_offline_and_executes_flag(self):
        import subprocess
        import tempfile
        from pathlib import Path

        online = connected_backend()
        with patch('ethercat_backend.subprocess.run') as mock_run:
            ok, msg = online.provision_brake_eeprom()
        self.assertFalse(ok)
        self.assertIn('Disconnect', msg)
        mock_run.assert_not_called()

        with tempfile.TemporaryDirectory() as folder:
            fake_bin = Path(folder) / 'ethercat_servo'
            fake_bin.write_text('#!/bin/sh\nexit 0\n', encoding='utf-8')
            fake_bin.chmod(0o755)
            offline = EtherCATBackend(str(fake_bin), iface='eno1')
            completed = subprocess.CompletedProcess(
                args=[str(fake_bin), 'eno1', '--provision-brake-eeprom'],
                returncode=0,
                stdout='EEPROM_BRAKE_SAVED: slave=1 do2_function=9 do2_logic=1 p02_01_untouched=1\nEEPROM_BRAKE_DONE: ok=1 slaves=6 saved=6\n',
                stderr='',
            )
            with patch('ethercat_backend.os.geteuid', return_value=0), \
                 patch('ethercat_backend.subprocess.run', return_value=completed) as mock_run:
                ok, msg = offline.provision_brake_eeprom()
            self.assertTrue(ok)
            self.assertIn('6/6', msg)
            mock_run.assert_called_once()
            self.assertEqual(mock_run.call_args[0][0], [str(fake_bin), 'eno1', '--provision-brake-eeprom'])

            failed = subprocess.CompletedProcess(
                args=[str(fake_bin), 'eno1', '--provision-brake-eeprom'],
                returncode=1,
                stdout='EEPROM_BRAKE_ERROR: slave=1 gagal\nEEPROM_BRAKE_DONE: ok=0 slaves=6 saved=0\n',
                stderr='',
            )
            with patch('ethercat_backend.os.geteuid', return_value=0), \
                 patch('ethercat_backend.subprocess.run', return_value=failed):
                ok_fail, msg_fail = offline.provision_brake_eeprom()
            self.assertFalse(ok_fail)
            self.assertIn('EEPROM_BRAKE_DONE', msg_fail)

    def test_blend_target_requires_active_and_validates_limits(self):
        standby = connected_backend()
        standby.motion_state = 'STANDBY'
        self.assertFalse(standby.blend_target({i: 0.0 for i in range(1, 7)}, 60))
        active = connected_backend()
        self.assertFalse(active.blend_target({1: 0.0, 2: 95.0, 3: 0.0, 4: 0.0, 5: 0.0, 6: 0.0}, 60))
        self.assertTrue(active.blend_target({1: 5.0, 2: 0.0, 3: 0.0, 4: 0.0, 5: 0.0, 6: 0.0}, 60))
        self.assertTrue(active.commands[-1].startswith('BLEND_TARGETS 60 6 '))

    def test_start_path_validates_limits_converts_pulses_and_clears_standby_weld(self):
        from kinematics import PULSES_PER_DEG, JOINT_SIGNS
        backend = self.standby(6)
        backend.tare_all()
        # Reject empty, too many waypoints, bad RPM, NaN, out-of-limits
        self.assertFalse(backend.start_path([], rpm=50))
        self.assertFalse(backend.start_path([[0.0] * 6] * 401, rpm=50))
        self.assertFalse(backend.start_path([[0.0] * 6], rpm=0))
        self.assertFalse(backend.start_path([[0.0] * 6], rpm=501))
        self.assertFalse(backend.start_path([[math.nan, 0, 0, 0, 0, 0]], rpm=50))
        self.assertFalse(backend.start_path([[0, 95.0, 0, 0, 0, 0]], rpm=50))  # J2 limit is [-100, 80]
        self.assertEqual(backend.commands, [])

        # Leftover manual weld in STANDBY auto-clears with WELD 0 before START_PATH.
        self.assertTrue(backend.set_weld(True))
        self.assertTrue(backend.weld_active)
        wps = [[1.0, 2.0, -1.0, 0.5, -2.0, 3.0], [2.0, 4.0, -2.0, 1.0, -4.0, 6.0]]
        self.assertTrue(backend.start_path(wps, rpm=120))
        self.assertFalse(backend.weld_active)
        self.assertEqual(backend.commands[-2], 'WELD 0\n')
        cmd = backend.commands[-1].strip().split()
        self.assertEqual(cmd[:5], ['START_PATH', '1', '120', '6', '2'])
        self.assertEqual(len(cmd), 5 + 12)
        # Verify JOINT_SIGNS (+1, -1, -1, -1, -1, +1) applied accurately on waypoint 1.
        expected_wp1 = [round(JOINT_SIGNS[i] * wps[0][i] * PULSES_PER_DEG[i]) for i in range(6)]
        self.assertEqual([int(x) for x in cmd[5:11]], expected_wp1)

        # In ACTIVE with weld ON (P2->P3), start_path preserves weld_active without sending WELD 0.
        backend._parse('MOTION_STATE: state=ACTIVE busy=0 request=1 reason=none')
        self.assertTrue(backend.set_weld(True))
        backend.commands.clear()
        self.assertTrue(backend.start_path(wps, rpm=80))
        self.assertTrue(backend.weld_active)
        self.assertEqual(len(backend.commands), 1)
        self.assertTrue(backend.commands[0].startswith('START_PATH 2 80 6 2 '))


class ProcessLifecycleTests(unittest.TestCase):
    def make_fake_controller(self, folder):
        from pathlib import Path
        import sys
        path = Path(folder) / 'fake_controller'
        path.write_text(f'#!{sys.executable}\n'
                        'import sys\n'
                        'print("READY_FOR_CONTROL: slaves=6 rpm=25 expected_wkc=18 cycle_ns=4000000", flush=True)\n'
                        f'print({packet()!r}, flush=True)\n'
                        'for line in sys.stdin:\n'
                        ' print("COMMAND: " + line.strip(), flush=True)\n'
                        ' if line.strip() == "QUIT": break\n')
        path.chmod(0o755)
        return path

    def wait_until(self, predicate, timeout=2):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return True
            time.sleep(0.01)
        return False

    def test_fake_process_receives_stop_quit_and_exits_cleanly(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            backend = EtherCATBackend(str(self.make_fake_controller(folder)))
            with patch('ethercat_backend.os.geteuid', return_value=0):
                self.assertTrue(backend.start(brake_confirmed=True))
            try:
                self.assertTrue(self.wait_until(lambda: backend.full_feedback))
                backend.stop(wait=True)
                self.assertFalse(backend.running)
                self.assertEqual(backend._proc.returncode, 0)
                backend._reader.join(timeout=1)
                log = '\n'.join(backend.event_log)
                self.assertIn('COMMAND: STOP', log)
                self.assertIn('COMMAND: QUIT', log)
            finally:
                backend.stop(wait=True)

    def test_feedback_watchdog_stops_stalled_fake_controller(self):
        import tempfile
        with tempfile.TemporaryDirectory() as folder:
            backend = EtherCATBackend(str(self.make_fake_controller(folder)))
            with patch('ethercat_backend.os.geteuid', return_value=0):
                self.assertTrue(backend.start(brake_confirmed=True))
            try:
                self.assertTrue(self.wait_until(lambda: backend.full_feedback))
                self.assertTrue(self.wait_until(lambda: not backend.running))
                self.assertIn('Feedback timeout', backend.last_error)
                self.assertFalse(backend.is_online)
            finally:
                backend.stop(wait=True)


if __name__ == '__main__':
    unittest.main()
