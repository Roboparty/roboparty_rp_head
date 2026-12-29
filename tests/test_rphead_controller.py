# SPDX-License-Identifier: GPL-3.0
"""Fake-motor unit tests for the pure-Python HeadController."""

from __future__ import annotations

import math
import pathlib
import sys
import time
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(ROOT / "python") not in sys.path:
    sys.path.insert(0, str(ROOT / "python"))

from roboparty_head.rphead_controller import HeadController  # noqa: E402

STATE_KEYS = {
    "initialized",
    "enabled",
    "yaw_deg",
    "pitch_deg",
    "yaw_target_deg",
    "pitch_target_deg",
    "yaw_temp_c",
    "pitch_temp_c",
    "yaw_error",
    "pitch_error",
    "yaw_spd_dps",
    "pitch_spd_dps",
}
DIAG_KEYS = {
    "control_loop_alive",
    "control_age_ms",
    "control_ticks",
    "mit_frame_count",
    "last_send_ok",
}


class FakeMotor:
    """Minimal motors_py MotorDriver stand-in."""

    def __init__(self, **_kwargs):
        self.motor_id = _kwargs.pop("motor_id")
        self.pos_rad = 0.0
        self.spd_rad_s = 0.0
        self.temp_c = 25.0
        self.error_id = 0
        self.response_count = 0
        self.respond_on_refresh = True
        self.respond_on_mit = True
        self.init_result = 0
        self.zero_result = None
        self.zero_raises: Exception | None = None
        self.mit_result = None
        self.mit_raises: Exception | None = None
        self.refresh_count = 0
        self.mit_calls: list[tuple[float, float, float, float, float]] = []
        self.bus_actions: list[str] = []

    def init_motor(self) -> int:
        self.bus_actions.append("init_motor")
        return self.init_result

    def lock_motor(self) -> None:
        self.bus_actions.append("lock_motor")

    def unlock_motor(self) -> None:
        self.bus_actions.append("unlock_motor")

    def set_motor_control_mode(self, _mode) -> None:
        self.bus_actions.append("set_motor_control_mode")

    def refresh_motor_status(self) -> None:
        self.bus_actions.append("refresh_motor_status")
        self.refresh_count += 1
        self.response_count += 1
        if self.respond_on_refresh:
            self.response_count = 0

    def motor_mit_cmd(self, p: float, v: float, kp: float, kd: float, t: float):
        self.bus_actions.append("motor_mit_cmd")
        self.mit_calls.append((p, v, kp, kd, t))
        if self.mit_raises is not None:
            raise self.mit_raises
        self.response_count += 1
        if self.respond_on_mit:
            self.response_count = 0
        return self.mit_result

    def set_motor_zero(self):
        self.bus_actions.append("set_motor_zero")
        if self.zero_raises is not None:
            raise self.zero_raises
        return self.zero_result

    def clear_motor_error(self) -> None:
        self.bus_actions.append("clear_motor_error")

    def get_motor_pos(self) -> float:
        return self.pos_rad

    def get_motor_spd(self) -> float:
        return self.spd_rad_s

    def get_motor_temperature(self) -> float:
        return self.temp_c

    def get_error_id(self) -> int:
        return self.error_id

    def get_response_count(self) -> int:
        return self.response_count


class FakeFactory:
    def __init__(self) -> None:
        self.motors: dict[int, FakeMotor] = {}
        self.create_calls: list[dict] = []

    def __call__(self, **kwargs):
        motor_id = int(kwargs["motor_id"])
        motor = FakeMotor(**kwargs)
        self.motors[motor_id] = motor
        self.create_calls.append(kwargs)
        return motor


class HeadControllerTest(unittest.TestCase):
    def wait_until(self, predicate, timeout: float = 1.5) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.002)
        self.fail("condition not met before timeout")

    def test_set_axis_gains_apply_on_next_control_tick(self) -> None:
        factory = FakeFactory()
        ctrl = HeadController(motor_factory=factory, kp=100.0, kd=2.0, control_dt=0.01)
        try:
            ctrl.init_motors(enable=True)
            yaw = factory.motors[1]
            pitch = factory.motors[2]
            self.wait_until(lambda: yaw.mit_calls and pitch.mit_calls)
            self.assertEqual(yaw.mit_calls[-1][2:4], (100.0, 2.0))
            self.assertEqual(pitch.mit_calls[-1][2:4], (100.0, 2.0))

            ctrl.set_axis_gains("yaw", 45.0, 5.5)
            self.wait_until(lambda: yaw.mit_calls[-1][2:4] == (45.0, 5.5))
            self.assertTrue(
                all(call[2:4] == (100.0, 2.0) for call in pitch.mit_calls),
                "yaw gain change must not alter pitch gains",
            )

            # Let yaw settle, then change pitch and confirm yaw stays unchanged.
            settle = len(yaw.mit_calls)
            self.wait_until(lambda: len(yaw.mit_calls) >= settle + 2)
            yaw_settled = len(yaw.mit_calls)
            ctrl.set_axis_gains(2, 60.0, 6.0)
            self.wait_until(lambda: pitch.mit_calls[-1][2:4] == (60.0, 6.0))
            self.assertTrue(
                all(call[2:4] == (45.0, 5.5) for call in yaw.mit_calls[yaw_settled:]),
                "pitch gain change must not alter yaw gains",
            )

            ctrl.set_gains(70.0, 7.5)
            self.wait_until(
                lambda: yaw.mit_calls[-1][2:4] == (70.0, 7.5)
                and pitch.mit_calls[-1][2:4] == (70.0, 7.5)
            )
            with self.assertRaises(ValueError):
                ctrl.set_axis_gains(3, 1.0, 1.0)
        finally:
            ctrl.deinit_motors()

    def test_gain_validation_rejects_invalid_and_accepts_zero(self) -> None:
        factory = FakeFactory()
        ctrl = HeadController(motor_factory=factory, kp=55.0, kd=5.0)
        try:
            bad_values = (float("nan"), float("inf"), float("-inf"), -1.0, -0.001)
            for bad in bad_values:
                with self.assertRaises(ValueError):
                    ctrl.set_axis_gains(1, bad, 5.0)
                with self.assertRaises(ValueError):
                    ctrl.set_axis_gains("pitch", 55.0, bad)
                with self.assertRaises(ValueError):
                    ctrl.set_gains(bad, 5.0)
                with self.assertRaises(ValueError):
                    ctrl.set_gains(55.0, bad)
            # Zero and positive finite gains are accepted.
            ctrl.set_axis_gains(1, 0.0, 0.0)
            ctrl.set_axis_gains("pitch", 55.0, 5.0)
            ctrl.set_gains(0.0, 0.0)
            ctrl.set_gains(100.0, 2.0)
        finally:
            ctrl.deinit_motors()

    def test_init_feedback_timeout_disables_motors_before_releasing(self) -> None:
        class NoRespondFactory(FakeFactory):
            def __call__(self, **kwargs):
                motor = super().__call__(**kwargs)
                motor.respond_on_refresh = False
                return motor

        factory = NoRespondFactory()
        ctrl = HeadController(motor_factory=factory)
        with self.assertRaises(RuntimeError):
            ctrl.init_motors(enable=True, feedback_timeout=0.02)
        yaw = factory.motors[1]
        pitch = factory.motors[2]
        self.assertIn("unlock_motor", yaw.bus_actions)
        self.assertIn("unlock_motor", pitch.bus_actions)
        self.assertFalse(ctrl.is_enabled())
        self.assertFalse(ctrl.is_initialized())
        ctrl.close()

    def test_enable_feedback_timeout_unlocks_kept_motors(self) -> None:
        factory = FakeFactory()
        ctrl = HeadController(motor_factory=factory)
        try:
            ctrl.init_motors(enable=False)
            yaw = factory.motors[1]
            pitch = factory.motors[2]
            yaw.respond_on_refresh = False
            pitch.respond_on_refresh = False
            with self.assertRaises(RuntimeError):
                ctrl.enable(feedback_timeout=0.02)
            self.assertGreaterEqual(yaw.bus_actions.count("unlock_motor"), 1)
            self.assertGreaterEqual(pitch.bus_actions.count("unlock_motor"), 1)
            self.assertFalse(ctrl.is_enabled())
            self.assertTrue(ctrl.is_initialized())
        finally:
            ctrl.deinit_motors()

    def test_enabled_refresh_reports_mit_send_failure(self) -> None:
        factory = FakeFactory()
        ctrl = HeadController(motor_factory=factory, kp=55.0, kd=5.0, control_dt=0.01)
        try:
            ctrl.init_motors(enable=True)
            yaw = factory.motors[1]
            pitch = factory.motors[2]
            self.wait_until(lambda: yaw.mit_calls and pitch.mit_calls)

            yaw.mit_result = False
            self.assertFalse(ctrl.refresh(timeout=0.05))
            self.assertFalse(ctrl.diagnostics()["last_send_ok"])

            yaw.mit_result = None
            # Let any in-flight failed fake call settle before checking recovery.
            time.sleep(0.03)
            self.assertTrue(ctrl.refresh(timeout=0.05))
            self.assertTrue(ctrl.diagnostics()["last_send_ok"])
            self.assertTrue(ctrl.is_enabled())
        finally:
            ctrl.deinit_motors()

    def test_state_is_read_only_robot_frame_and_has_no_torque_or_mos(self) -> None:
        factory = FakeFactory()
        ctrl = HeadController(
            motor_factory=factory,
            yaw_zero=10.0,
            pitch_zero=-5.0,
            control_dt=0.01,
        )
        try:
            before_init = ctrl.state()
            self.assertEqual(set(before_init), STATE_KEYS)
            self.assertFalse(before_init["initialized"])
            self.assertFalse(before_init["enabled"])
            self.assertEqual(before_init["yaw_deg"], 0.0)

            ctrl.init_motors(enable=True)
            yaw = factory.motors[1]
            pitch = factory.motors[2]
            yaw.pos_rad = math.radians(20.0)
            pitch.pos_rad = math.radians(-10.0)
            yaw.temp_c = 33.5
            pitch.temp_c = 27.0
            yaw.error_id = 2
            pitch.error_id = 0
            yaw.spd_rad_s = math.radians(30.0)
            pitch.spd_rad_s = math.radians(-15.0)

            ctrl.move(1, 15.0)
            ctrl.move("pitch", -8.0)
            ctrl.disable()

            actions_before = len(yaw.bus_actions) + len(pitch.bus_actions)
            state = ctrl.state()
            speed_yaw = ctrl.get_spd(1)
            speed_pitch = ctrl.get_spd("pitch")
            actions_after = len(yaw.bus_actions) + len(pitch.bus_actions)

            self.assertEqual(actions_after, actions_before, "state/get_spd must not send CAN")
            self.assertEqual(set(state), STATE_KEYS)
            self.assertTrue(state["initialized"])
            self.assertFalse(state["enabled"])
            self.assertAlmostEqual(state["yaw_deg"], 10.0, places=5)
            self.assertAlmostEqual(state["pitch_deg"], -5.0, places=5)
            self.assertAlmostEqual(state["yaw_target_deg"], 15.0, places=5)
            self.assertAlmostEqual(state["pitch_target_deg"], -8.0, places=5)
            self.assertEqual(state["yaw_temp_c"], 33.5)
            self.assertEqual(state["pitch_temp_c"], 27.0)
            self.assertEqual(state["yaw_error"], 2)
            self.assertEqual(state["pitch_error"], 0)
            self.assertAlmostEqual(state["yaw_spd_dps"], 30.0, places=5)
            self.assertAlmostEqual(state["pitch_spd_dps"], -15.0, places=5)
            self.assertNotIn("yaw_torque_nm", state)
            self.assertNotIn("yaw_mos_c", state)
            self.assertAlmostEqual(speed_yaw, 30.0, places=5)
            self.assertAlmostEqual(speed_pitch, -15.0, places=5)
        finally:
            ctrl.deinit_motors()

    def test_read_only_init_and_refresh_success_and_timeout(self) -> None:
        factory = FakeFactory()
        ctrl = HeadController(
            motor_factory=factory,
            yaw_zero=10.0,
            pitch_zero=-5.0,
        )
        try:
            ctrl.init_motors(enable=False)
            self.assertTrue(ctrl.is_initialized())
            self.assertFalse(ctrl.is_enabled())
            yaw = factory.motors[1]
            pitch = factory.motors[2]
            self.assertNotIn("init_motor", yaw.bus_actions)
            self.assertNotIn("lock_motor", yaw.bus_actions)
            self.assertNotIn("unlock_motor", yaw.bus_actions)
            self.assertNotIn("init_motor", pitch.bus_actions)
            self.assertEqual(yaw.refresh_count, 1)
            self.assertEqual(pitch.refresh_count, 1)
            # Read-only init aligns the target with current position.
            state = ctrl.state()
            self.assertAlmostEqual(state["yaw_target_deg"], state["yaw_deg"])
            self.assertAlmostEqual(state["pitch_target_deg"], state["pitch_deg"])

            yaw_before = yaw.refresh_count
            pitch_before = pitch.refresh_count
            self.assertTrue(ctrl.refresh(timeout=0.1))
            self.assertEqual(yaw.refresh_count, yaw_before + 1)
            self.assertEqual(pitch.refresh_count, pitch_before + 1)
            self.assertTrue(ctrl.is_initialized())
            self.assertFalse(ctrl.is_enabled())

            yaw.respond_on_refresh = False
            pitch.respond_on_refresh = False
            self.assertEqual(yaw.response_count, 0)
            started = time.monotonic()
            self.assertFalse(ctrl.refresh(timeout=0.02))
            self.assertGreaterEqual(time.monotonic() - started, 0.015)
            self.assertFalse(ctrl.is_enabled())
            self.assertTrue(ctrl.is_initialized())
        finally:
            ctrl.deinit_motors()
        self.assertFalse(ctrl.is_initialized())

    def test_enabled_refresh_resends_mit_without_zero_gain_status_frame(self) -> None:
        factory = FakeFactory()
        ctrl = HeadController(motor_factory=factory, kp=55.0, kd=5.0, control_dt=0.05)
        try:
            ctrl.init_motors(enable=True)
            yaw = factory.motors[1]
            pitch = factory.motors[2]
            self.wait_until(lambda: yaw.mit_calls and pitch.mit_calls)
            ctrl.move(1, 12.0)
            refresh_before = (yaw.refresh_count, pitch.refresh_count)
            mit_before = (len(yaw.mit_calls), len(pitch.mit_calls))

            self.assertTrue(ctrl.refresh(timeout=0.05))
            self.assertEqual(
                (yaw.refresh_count, pitch.refresh_count),
                refresh_before,
                "enabled refresh must not send zero-gain status frames",
            )
            self.assertGreater(len(yaw.mit_calls), mit_before[0])
            self.assertGreater(len(pitch.mit_calls), mit_before[1])
            self.assertTrue(ctrl.is_enabled())
            self.assertTrue(ctrl.is_initialized())
            self.assertIn((55.0, 5.0), [call[2:4] for call in yaw.mit_calls])
        finally:
            ctrl.deinit_motors()

    def test_set_zero_confirm_disabled_and_return_value(self) -> None:
        factory = FakeFactory()
        ctrl = HeadController(motor_factory=factory)
        try:
            with self.assertRaises(PermissionError):
                ctrl.set_zero(1)
            with self.assertRaises(RuntimeError):
                ctrl.set_zero(1, confirm=True)

            ctrl.init_motors(enable=False)
            yaw = factory.motors[1]
            pitch = factory.motors[2]
            with self.assertRaises(PermissionError):
                ctrl.set_zero("yaw", confirm=False)
            self.assertNotIn("set_motor_zero", yaw.bus_actions)

            self.assertIs(ctrl.set_zero(1, confirm=True), True)
            self.assertIn("set_motor_zero", yaw.bus_actions)

            yaw.zero_result = False
            self.assertIs(ctrl.set_zero(1, confirm=True), False)
            yaw.zero_result = None

            pitch.zero_raises = RuntimeError("zero send failed")
            with self.assertRaises(RuntimeError):
                ctrl.set_zero(2, confirm=True)
            pitch.zero_raises = None

            ctrl.init_motors(enable=True)
            self.assertTrue(ctrl.is_enabled())
            yaw_before = yaw.bus_actions.count("set_motor_zero")
            with self.assertRaises(RuntimeError):
                ctrl.set_zero(1, confirm=True)
            self.assertEqual(yaw.bus_actions.count("set_motor_zero"), yaw_before)
        finally:
            ctrl.deinit_motors()

    def test_diagnostics_track_control_loop(self) -> None:
        factory = FakeFactory()
        ctrl = HeadController(motor_factory=factory, control_dt=0.01)
        initial = ctrl.diagnostics()
        self.assertEqual(set(initial), DIAG_KEYS)
        self.assertFalse(initial["control_loop_alive"])
        self.assertEqual(initial["control_age_ms"], -1)
        self.assertEqual(initial["control_ticks"], 0)
        self.assertEqual(initial["mit_frame_count"], 0)
        self.assertTrue(initial["last_send_ok"])
        try:
            ctrl.init_motors(enable=True)
            self.wait_until(
                lambda: ctrl.diagnostics()["control_ticks"] >= 2
                and ctrl.diagnostics()["mit_frame_count"] >= 4
            )
            running = ctrl.diagnostics()
            self.assertTrue(running["control_loop_alive"])
            self.assertGreaterEqual(running["control_age_ms"], 0)
            self.assertLessEqual(running["control_age_ms"], 1500)
            self.assertTrue(running["last_send_ok"])

            factory.motors[1].mit_raises = RuntimeError("tx failed")
            self.wait_until(lambda: ctrl.diagnostics()["last_send_ok"] is False)
            self.assertTrue(ctrl.diagnostics()["control_loop_alive"])
            factory.motors[1].mit_raises = None
            self.wait_until(lambda: ctrl.diagnostics()["last_send_ok"] is True)

            ctrl.disable()
            stopped = ctrl.diagnostics()
            self.assertFalse(stopped["control_loop_alive"])
            self.assertGreater(stopped["control_ticks"], 0)
        finally:
            ctrl.deinit_motors()
        final = ctrl.diagnostics()
        self.assertFalse(final["control_loop_alive"])

    def test_default_limits_match_forward_bow_calibration(self) -> None:
        from roboparty_head import (
            DEFAULT_LIMIT_MAX,
            DEFAULT_LIMIT_MIN,
            DEFAULT_PITCH_LIMITS,
            DEFAULT_YAW_LIMITS,
        )
        self.assertEqual(DEFAULT_LIMIT_MIN, (-102.0, -57.0))
        self.assertEqual(DEFAULT_LIMIT_MAX, (102.0, -3.0))
        self.assertEqual(DEFAULT_YAW_LIMITS, (-102.0, 102.0))
        self.assertEqual(DEFAULT_PITCH_LIMITS, (-57.0, -3.0))

    def test_legacy_status_and_motion_behavior_remains_compatible(self) -> None:
        factory = FakeFactory()
        ctrl = HeadController(motor_factory=factory, control_dt=0.01)
        try:
            ctrl.set_limits(1, -10.0, 10.0)
            ctrl.set_limits(2, -5.0, 5.0)
            ctrl.init_motors(enable=False)
            yaw = factory.motors[1]
            pitch = factory.motors[2]
            yaw.pos_rad = math.radians(3.0)
            yaw.temp_c = 31.0
            yaw.error_id = 1
            yaw.response_count = 2
            status = ctrl.status()
            self.assertEqual(len(status), 2)
            self.assertEqual(
                set(status[0]),
                {"axis", "name", "id", "present", "deg", "raw_deg", "temp_c", "error", "pending"},
            )
            self.assertEqual(status[0]["axis"], 1)
            self.assertEqual(status[0]["name"], "yaw")
            self.assertEqual(status[0]["id"], 1)
            self.assertTrue(status[0]["present"])
            self.assertAlmostEqual(status[0]["deg"], 3.0, places=5)
            self.assertAlmostEqual(status[0]["raw_deg"], 3.0, places=5)
            self.assertEqual(status[0]["temp_c"], 31.0)
            self.assertEqual(status[0]["error"], 1)
            self.assertEqual(status[0]["pending"], 2)
            self.assertAlmostEqual(ctrl.get_joint_deg("yaw"), 3.0, places=5)
            self.assertAlmostEqual(ctrl.get_raw_joint_deg(1), 3.0, places=5)
            self.assertEqual(ctrl.get_temp(1), 31.0)
            self.assertEqual(ctrl.get_error(1), 1)

            with self.assertRaises(RuntimeError):
                ctrl.move(1, 0.0)
            ctrl.enable()
            self.assertTrue(ctrl.is_enabled())
            self.assertEqual(ctrl.move(1, 50.0), 10.0)
            self.assertEqual(ctrl.look_at(50.0, -50.0), (10.0, -5.0))
            self.wait_until(lambda: len(yaw.mit_calls) > 0 and len(pitch.mit_calls) > 0)
            ctrl.disable()
            self.assertFalse(ctrl.is_enabled())
            self.assertTrue(ctrl.is_initialized())
        finally:
            ctrl.deinit_motors()


if __name__ == "__main__":
    unittest.main()
