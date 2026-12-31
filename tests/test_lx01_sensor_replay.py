"""Native replay of the offline LX-01 heading and linear-axis modules."""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


class SensorReplay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        compiler = (os.environ.get('CC') or shutil.which('cc') or shutil.which('gcc')
                    or shutil.which('cl'))
        if not compiler:
            raise unittest.SkipTest('Run with native GCC/Clang or Visual Studio developer shell')
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.exe = Path(tmp.name) / ('sensor.exe' if os.name == 'nt' else 'sensor')
        car = Path(__file__).resolve().parents[1] / 'firmware/vehicle'
        sources = [car / 'Src/vehicle_imu.c', car / 'Src/vehicle_home.c', car / 'Src/vehicle_axis.c',
                   car / 'tests/sensor_replay.c']
        axis_source = car / 'tests/axis_replay.c'
        if Path(compiler).stem.lower() == 'cl':
            args = ['/nologo', '/std:c11', '/W4', '/WX', '/I' + str(car / 'Inc'), *sources,
                    '/Fe:' + str(cls.exe)]
        else:
            args = ['-std=c99', '-Wall', '-Wextra', '-Werror', '-I', car / 'Inc', *sources,
                    '-o', cls.exe]
        subprocess.run([compiler, *args], check=True, cwd=tmp.name)
        cls.task = Path(tmp.name) / ('task.exe' if os.name == 'nt' else 'task')
        task_sources = [car / 'Src/vehicle_task_guard.c', car / 'tests/task_guard_replay.c']
        if Path(compiler).stem.lower() == 'cl':
            args = ['/nologo', '/std:c11', '/W4', '/WX', '/I' + str(car / 'Inc'), *task_sources,
                    '/Fe:' + str(cls.task)]
        else:
            args = ['-std=c99', '-Wall', '-Wextra', '-Werror', '-I', car / 'Inc', *task_sources,
                    '-o', cls.task]
        subprocess.run([compiler, *args], check=True, cwd=tmp.name)
        cls.ledger = Path(tmp.name) / ('ledger.exe' if os.name == 'nt' else 'ledger')
        ledger_sources = [car / 'Src/vehicle_task_ledger.c', car / 'tests/task_ledger_replay.c']
        if Path(compiler).stem.lower() == 'cl':
            args = ['/nologo', '/std:c11', '/W4', '/WX', '/I' + str(car / 'Inc'), *ledger_sources,
                    '/Fe:' + str(cls.ledger)]
        else:
            args = ['-std=c99', '-Wall', '-Wextra', '-Werror', '-I', car / 'Inc', *ledger_sources,
                    '-o', cls.ledger]
        subprocess.run([compiler, *args], check=True, cwd=tmp.name)
        cls.axis = Path(tmp.name) / ('axis.exe' if os.name == 'nt' else 'axis')
        if Path(compiler).stem.lower() == 'cl':
            args = ['/nologo', '/std:c11', '/W4', '/WX', '/I' + str(car / 'Inc'),
                    car / 'Src/vehicle_axis.c', axis_source, '/Fe:' + str(cls.axis)]
        else:
            args = ['-std=c99', '-Wall', '-Wextra', '-Werror', '-I', car / 'Inc',
                    car / 'Src/vehicle_axis.c', axis_source, '-o', cls.axis]
        subprocess.run([compiler, *args], check=True, cwd=tmp.name)
        cls.manipulator = Path(tmp.name) / ('manipulator.exe' if os.name == 'nt' else 'manipulator')
        manip_sources = [car / 'Src/vehicle_gripper.c', car / 'Src/vehicle_tray.c',
                         car / 'tests/manipulator_replay.c']
        if Path(compiler).stem.lower() == 'cl':
            args = ['/nologo', '/std:c11', '/W4', '/WX', '/I' + str(car / 'Inc'), *manip_sources,
                    '/Fe:' + str(cls.manipulator)]
        else:
            args = ['-std=c99', '-Wall', '-Wextra', '-Werror', '-I', car / 'Inc', *manip_sources,
                    '-o', cls.manipulator]
        subprocess.run([compiler, *args], check=True, cwd=tmp.name)

    def replay(self, case):
        result = subprocess.run([self.exe, case], capture_output=True, text=True, timeout=5)
        self.assertEqual(result.returncode, 0, result.stderr)

    def axis_replay(self, case):
        result = subprocess.run([self.axis, case], capture_output=True, text=True, timeout=5)
        self.assertEqual(result.returncode, 0, result.stderr)

    def manipulator_replay(self, case):
        result = subprocess.run([self.manipulator, case], capture_output=True, text=True, timeout=5)
        self.assertEqual(result.returncode, 0, result.stderr)

    def task_replay(self, case):
        result = subprocess.run([self.task, case], capture_output=True, text=True, timeout=5)
        self.assertEqual(result.returncode, 0, result.stderr)

    def ledger_replay(self, case):
        result = subprocess.run([self.ledger, case], capture_output=True, text=True, timeout=5)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_imu_stillness_and_wrap(self):
        self.replay('imu_startup')

    def test_imu_independent_age_and_reference_recovery(self):
        self.replay('imu_age')

    def test_imu_single_bit_errors_partial_and_overflow(self):
        self.replay('imu_damage')

    def test_home_lift_and_slide_closed_loop(self):
        self.replay('home_cycle')

    def test_home_conflicting_bouncing_or_untrusted_limits(self):
        self.replay('home_limits')

    def test_home_cached_stale_and_reordered_samples(self):
        self.replay('home_freshness')

    def test_home_stall_wrong_direction_and_travel_budgets(self):
        self.replay('home_motion')

    def test_home_repeated_requests_cannot_postpone_timeout(self):
        self.replay('home_timeout')

    def test_home_reset_rejects_held_request(self):
        self.replay('home_reset')

    def test_home_missed_second_contact_cannot_exceed_first_contact(self):
        self.replay('home_missed_return')

    def test_home_anti_drop_interlock_estop_and_hold_drift(self):
        self.replay('home_protection')

    def test_axis_nominal_positioning_and_cancel(self):
        self.axis_replay('normal_motion')

    def test_axis_invalid_requests_and_interlocks(self):
        self.axis_replay('invalid_inputs')

    def test_axis_feedback_freshness_and_limits(self):
        self.axis_replay('feedback_and_limits')

    def test_axis_drift_correction_and_cancelled_motion(self):
        self.axis_replay('drift_and_cancel')

    def test_axis_repeated_request_cannot_extend_timeout(self):
        self.axis_replay('repeated_request_timeout')

    def test_axis_stall_and_settling_hold(self):
        self.axis_replay('stalled_and_holding')

    def test_gripper_open_close_cancel_and_hold(self):
        self.manipulator_replay('gripper_cycle')

    def test_gripper_close_requires_object_confirmation_when_requested(self):
        self.manipulator_replay('gripper_confirmation')

    def test_gripper_feedback_and_interlock_faults(self):
        self.manipulator_replay('gripper_faults')

    def test_gripper_repeated_request_cannot_extend_timeout(self):
        self.manipulator_replay('gripper_timeout')

    def test_tray_three_slot_cycle_and_cancel(self):
        self.manipulator_replay('tray_cycle')

    def test_tray_interlocks_and_estop(self):
        self.manipulator_replay('tray_interlocks')

    def test_tray_feedback_and_stall(self):
        self.manipulator_replay('tray_feedback')

    def test_tray_repeated_request_cannot_extend_timeout(self):
        self.manipulator_replay('tray_timeout')

    def test_task_guard_normal_release_sequence(self):
        self.task_replay('normal_release')

    def test_task_guard_no_release_cancel_and_completion(self):
        self.task_replay('no_release_and_cancel')

    def test_task_guard_rejects_ordering_changes(self):
        self.task_replay('ordering_faults')

    def test_task_guard_stale_estop_and_slot_validation(self):
        self.task_replay('stale_estop_and_slot')

    def test_task_guard_repeated_request_cannot_extend_timeout(self):
        self.task_replay('repeated_request_timeout')

    def test_task_guard_zero_timestamp_still_times_out(self):
        self.task_replay('zero_timestamp_timeout')

    def test_task_guard_conflicting_request_locks(self):
        self.task_replay('conflicting_request_locks')

    def test_task_guard_null_input_locks(self):
        self.task_replay('null_input_locks')

    def test_task_guard_phase_request_is_idempotent(self):
        self.task_replay('phase_request_is_idempotent')

    def test_task_guard_cancel_cannot_clear_lock(self):
        self.task_replay('cancel_lock')

    def test_task_ledger_first_batch_and_switch(self):
        self.ledger_replay('first_batch_and_switch')

    def test_task_ledger_completes_second_batch(self):
        self.ledger_replay('complete_second_batch')

    def test_task_ledger_rejects_duplicate_and_order(self):
        self.ledger_replay('duplicate_and_order_lock')

    def test_task_ledger_rejects_wrong_data_and_unknown(self):
        self.ledger_replay('wrong_data_and_cross_batch_lock')

    def test_task_ledger_rejects_invalid_configuration(self):
        self.ledger_replay('invalid_configuration_rejected')
