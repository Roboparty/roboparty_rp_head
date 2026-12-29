# SPDX-License-Identifier: GPL-3.0
"""Pure-Python two-axis head controller built on ``motors_py``.

Mirrors ``src/head_controller.cpp`` (LRO_PJ2_55_5550, MIT PD servo at 100 Hz) without
building the C++ library. By default ``init_motors(enable=False)`` only creates the
drivers and reads feedback; enabling and motion require ``enable=True`` explicitly.
"""

from __future__ import annotations

import math
import threading
import time
from typing import Any, Callable, Iterable

try:
    import motors_py  # type: ignore
except ImportError:  # pragma: no cover - depends on the board install
    motors_py = None

AXIS_YAW = 1
AXIS_PITCH = 2
_AXIS_ALIASES = {
    "yaw": AXIS_YAW,
    "pitch": AXIS_PITCH,
    "1": AXIS_YAW,
    "2": AXIS_PITCH,
}

LRO_MODEL_5550 = 0
# [yaw, pitch] deg. Pitch zero is the forward/down lower mechanical stop from
# forward-bow calibration; -30 is the normal level posture. Keep 3 deg from
# the mechanical travel [-60, 0].
DEFAULT_LIMIT_MIN = (-102.0, -57.0)
DEFAULT_LIMIT_MAX = (102.0, -3.0)
DEFAULT_YAW_LIMITS = (DEFAULT_LIMIT_MIN[0], DEFAULT_LIMIT_MAX[0])
DEFAULT_PITCH_LIMITS = (DEFAULT_LIMIT_MIN[1], DEFAULT_LIMIT_MAX[1])
DEFAULT_KP = 100.0
DEFAULT_KD = 2.0
DEFAULT_CONTROL_DT = 0.01
DEFAULT_SPEED_DEG_S = 30.0
# Each axis is refreshed (zero MIT feedback frame) every ~500 ms. If pending
# response_count keeps growing past this (~1 s at 100 Hz) feedback/send is
# stalled; motors_py gives no send return value, so this is the usable proxy.
FEEDBACK_STALE_COUNT = 100


def _axis_index(axis: int | str) -> int:
    if isinstance(axis, int):
        if axis == AXIS_YAW:
            return 0
        if axis == AXIS_PITCH:
            return 1
        raise ValueError("axis must be 1/yaw or 2/pitch")
    key = str(axis).strip().lower()
    if key in _AXIS_ALIASES:
        return 0 if _AXIS_ALIASES[key] == AXIS_YAW else 1
    raise ValueError("axis must be 1/yaw or 2/pitch")


def _clamp(value: float, low: float, high: float) -> float:
    return low if value < low else high if value > high else value


def _validate_gains(kp: float, kd: float) -> tuple[float, float]:
    kp_f = float(kp)
    kd_f = float(kd)
    if not math.isfinite(kp_f) or not math.isfinite(kd_f) or kp_f < 0.0 or kd_f < 0.0:
        raise ValueError("kp and kd must be finite and >= 0")
    return kp_f, kd_f


def step_towards(current: float, target: float, max_step: float) -> float:
    """Move ``current`` toward ``target`` by at most ``max_step``."""
    diff = target - current
    if abs(diff) <= max_step:
        return target
    return current + (max_step if diff > 0 else -max_step)


class HeadController:
    """Two LRO head motors (axis 1 = yaw, axis 2 = pitch) driven by ``motors_py``."""

    def __init__(
        self,
        can_interface: str = "can0",
        yaw_id: int = 1,
        pitch_id: int = 2,
        *,
        interface_type: str = "can",
        kp: float = DEFAULT_KP,
        kd: float = DEFAULT_KD,
        control_dt: float = DEFAULT_CONTROL_DT,
        motor_factory: Callable[..., Any] | None = None,
        yaw_zero: float = 0.0,
        pitch_zero: float = 0.0,
    ) -> None:
        """``yaw_zero`` / ``pitch_zero`` are the encoder angles (deg) of the
        mechanical zero.  All public angles (limits, status, move, look_at) are
        in the robot frame, i.e. ``raw_deg - zero``.

        Forward-bow calibration records pitch 0 at the forward/down mechanical
        lower stop; negative pitch tilts back/up (normal level posture ~= -30)."""
        if motor_factory is None:
            if motors_py is None:
                raise RuntimeError("motors_py is not installed")
            motor_factory = motors_py.MotorDriver.create_motor
        self._factory = motor_factory
        self.can_interface = can_interface
        self.interface_type = str(interface_type)
        self.yaw_id = int(yaw_id)
        self.pitch_id = int(pitch_id)
        self._ids = (self.yaw_id, self.pitch_id)
        self._kp = [float(kp), float(kp)]
        self._kd = [float(kd), float(kd)]
        self._dt = float(control_dt)

        self._limit_min = list(DEFAULT_LIMIT_MIN)
        self._limit_max = list(DEFAULT_LIMIT_MAX)
        self._zero = [float(yaw_zero), float(pitch_zero)]
        self._motors: list[Any | None] = [None, None]

        self._lock = threading.RLock()
        self._final = [0.0, 0.0]   # rad
        self._current = [0.0, 0.0]  # rad
        self._speed = [DEFAULT_SPEED_DEG_S, DEFAULT_SPEED_DEG_S]  # deg/s
        self._enabled = False
        self._opened = False
        self._thread: threading.Thread | None = None
        self._running = False
        self._refresh_index = 0  # alternate refresh target: yaw, pitch, yaw, ...
        # control-loop diagnostics (see diagnostics())
        self._control_last_tick_at = 0.0  # time.monotonic(); 0 = never ticked
        self._control_ticks = 0
        self._mit_frame_count = 0
        self._last_send_ok = True

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    # -- robot frame <-> raw encoder frame --------------------------------
    def _robot_deg(self, index: int, raw_deg: float) -> float:
        return float(raw_deg) - self._zero[index]

    def _raw_rad(self, index: int, deg: float) -> float:
        return math.radians(float(deg) + self._zero[index])

    @property
    def zero_offsets(self) -> tuple[float, float]:
        """Encoder angle of the mechanical zero per axis (deg)."""
        return (self._zero[0], self._zero[1])

    def set_zero_offsets(self, yaw_zero: float | None = None,
                         pitch_zero: float | None = None) -> tuple[float, float]:
        """Set the software zero (robot frame) without touching the motors."""
        with self._lock:
            if yaw_zero is not None:
                self._zero[0] = float(yaw_zero)
            if pitch_zero is not None:
                self._zero[1] = float(pitch_zero)
        return (self._zero[0], self._zero[1])

    def probe(self, timeout: float = 0.2) -> list[dict[str, Any]]:
        """Read-only: create drivers, request feedback, return status. Never enables."""
        try:
            self._create_motors()
            self._wait_feedback(timeout)
            return self.status()
        finally:
            # Drop the drivers without sending enable/disable; the C++ destructor
            # removes the CAN callback.
            self._release_motors()

    def init_motors(self, enable: bool = False, feedback_timeout: float = 0.1) -> None:
        """Create motors. With ``enable=False`` only feedback is read.

        With ``enable=True`` this calls the driver's ``init_motor()`` (which enables the
        motors), switches to MIT mode and starts the 100 Hz control thread.
        """
        self._create_motors()
        if not enable:
            try:
                self._wait_feedback(feedback_timeout)
            except Exception:
                self._release_motors()
                raise
            with self._lock:
                for i, motor in enumerate(self._motors):
                    assert motor is not None
                    self._current[i] = float(motor.get_motor_pos())
                    self._final[i] = self._current[i]
                self._opened = True
            return

        try:
            for index, motor in enumerate(self._motors):
                if motor is None:
                    raise RuntimeError("head motor not created")
                error = int(motor.init_motor())
                if error != 0:
                    raise RuntimeError(
                        f"head motor init failed (id={self._ids[index]}, error={error})"
                    )
                if motors_py is not None:
                    motor.set_motor_control_mode(motors_py.MotorControlMode.MIT)

            self._wait_feedback(feedback_timeout)
            with self._lock:
                for i, motor in enumerate(self._motors):
                    assert motor is not None
                    self._current[i] = float(motor.get_motor_pos())
                    self._final[i] = self._current[i]
                self._opened = True
                self._enabled = True
            self._start_control()
        except Exception:
            # init_motor()/lock_motor() may already have enabled torque; make
            # sure both motors are explicitly disabled before dropping refs.
            self._unlock_motors_safely(self._motors)
            self._release_motors()
            raise

    def enable(self, feedback_timeout: float = 0.1) -> None:
        """Enable both motors and resume the control thread."""
        if not self._motors[0] or not self._motors[1]:
            raise RuntimeError("head motors not initialized: call init_motors() first")
        motors = list(self._motors)
        try:
            for motor in self._motors:
                if motor is None:
                    raise RuntimeError("head motor not created")
                if motors_py is not None:
                    motor.set_motor_control_mode(motors_py.MotorControlMode.MIT)
                motor.lock_motor()
            self._wait_feedback(feedback_timeout)
            with self._lock:
                for i, motor in enumerate(self._motors):
                    assert motor is not None
                    self._current[i] = float(motor.get_motor_pos())
                    self._final[i] = self._current[i]
                self._opened = True
                self._enabled = True
            self._start_control()
        except Exception:
            self._unlock_motors_safely(motors)
            with self._lock:
                self._enabled = False
            raise

    def disable(self) -> None:
        """Stop commanding and disable both motors."""
        self._stop_control()
        with self._lock:
            self._enabled = False
        for motor in self._motors:
            if motor is not None:
                motor.unlock_motor()

    def force_disable(self) -> None:
        """Send unlock commands to both motors even if init_motors() was not called."""
        try:
            self._create_motors()
            self.disable()
        finally:
            self._release_motors()
            with self._lock:
                self._opened = False

    def deinit_motors(self) -> None:
        """Stop, disable and release both motor drivers."""
        self.disable()
        self._release_motors()
        with self._lock:
            self._opened = False

    def is_initialized(self) -> bool:
        with self._lock:
            return bool(self._opened)

    def is_enabled(self) -> bool:
        with self._lock:
            return bool(self._enabled)

    def close(self) -> None:
        self.deinit_motors()

    def __enter__(self) -> "HeadController":
        return self

    def __exit__(self, *_exc: object) -> None:
        self.deinit_motors()

    # ------------------------------------------------------------------
    # Motion
    # ------------------------------------------------------------------

    def move(self, axis: int | str, deg: float, speed: float = DEFAULT_SPEED_DEG_S) -> float:
        """Set one axis target (deg). Non-blocking; returns the clamped target."""
        index = _axis_index(axis)
        target = _clamp(float(deg), self._limit_min[index], self._limit_max[index])
        with self._lock:
            self._require_enabled()
            self._final[index] = self._raw_rad(index, target)
            self._speed[index] = speed if speed > 0 else DEFAULT_SPEED_DEG_S
        return target

    def look_at(
        self,
        yaw_deg: float,
        pitch_deg: float,
        yaw_speed: float = DEFAULT_SPEED_DEG_S,
        pitch_speed: float = DEFAULT_SPEED_DEG_S,
    ) -> tuple[float, float]:
        """Set yaw/pitch targets together (deg). Non-blocking; returns clamped targets."""
        yaw = _clamp(float(yaw_deg), self._limit_min[0], self._limit_max[0])
        pitch = _clamp(float(pitch_deg), self._limit_min[1], self._limit_max[1])
        with self._lock:
            self._require_enabled()
            self._final[0] = self._raw_rad(0, yaw)
            self._final[1] = self._raw_rad(1, pitch)
            self._speed[0] = yaw_speed if yaw_speed > 0 else DEFAULT_SPEED_DEG_S
            self._speed[1] = pitch_speed if pitch_speed > 0 else DEFAULT_SPEED_DEG_S
        return yaw, pitch

    # ------------------------------------------------------------------
    # Queries / configuration
    # ------------------------------------------------------------------

    def status(self) -> list[dict[str, Any]]:
        result = []
        for index, motor in enumerate(self._motors):
            if motor is None:
                result.append({"axis": index + 1, "present": False})
                continue
            raw_deg = float(motor.get_motor_pos()) * 180.0 / math.pi
            result.append({
                "axis": index + 1,
                "name": "yaw" if index == 0 else "pitch",
                "id": self._ids[index],
                "present": True,
                "deg": self._robot_deg(index, raw_deg),
                "raw_deg": raw_deg,
                "temp_c": float(motor.get_motor_temperature()),
                "error": int(motor.get_error_id()),
                "pending": int(motor.get_response_count()),
            })
        return result

    def state(self) -> dict[str, Any]:
        """Read-only cached snapshot in the robot frame (sends no CAN frames).

        Position/target/speed are in degrees; torque and MOS temperature are
        intentionally not exposed.
        """
        with self._lock:
            targets = [math.degrees(self._final[i]) - self._zero[i] for i in range(2)]
            degs = [0.0, 0.0]
            temps = [0.0, 0.0]
            errors = [0, 0]
            speeds = [0.0, 0.0]
            for index, motor in enumerate(self._motors):
                if motor is None:
                    continue
                raw_deg = math.degrees(float(motor.get_motor_pos()))
                degs[index] = self._robot_deg(index, raw_deg)
                temps[index] = float(motor.get_motor_temperature())
                errors[index] = int(motor.get_error_id())
                speeds[index] = math.degrees(float(motor.get_motor_spd()))
            return {
                "initialized": bool(self._opened),
                "enabled": bool(self._enabled),
                "yaw_deg": degs[0],
                "pitch_deg": degs[1],
                "yaw_target_deg": targets[0],
                "pitch_target_deg": targets[1],
                "yaw_temp_c": temps[0],
                "pitch_temp_c": temps[1],
                "yaw_error": errors[0],
                "pitch_error": errors[1],
                "yaw_spd_dps": speeds[0],
                "pitch_spd_dps": speeds[1],
            }

    def refresh(self, timeout: float = 0.2) -> bool:
        """Request and wait for fresh type-1 feedback; never changes enable state.

        Enabled motors get their current holding MIT command resent instead of a
        zero-gain status frame (which would briefly drop torque).  Disabled motors
        use the driver's status refresh.  Returns False on timeout or failure
        instead of raising.
        """
        with self._lock:
            if not self._opened or any(motor is None for motor in self._motors):
                return False
            motors = [motor for motor in self._motors if motor is not None]
            if self._enabled:
                try:
                    send_ok = True
                    for index, motor in enumerate(motors):
                        result = motor.motor_mit_cmd(
                            self._current[index], 0.0,
                            self._kp[index], self._kd[index], 0.0,
                        )
                        if result is False:
                            send_ok = False
                except Exception:
                    self._last_send_ok = False
                    return False
                self._mit_frame_count += len(motors)
                self._last_send_ok = send_ok
                if not send_ok:
                    return False
            else:
                try:
                    if motors_py is not None:
                        for motor in motors:
                            motor.set_motor_control_mode(motors_py.MotorControlMode.MIT)
                    for motor in motors:
                        motor.refresh_motor_status()
                except Exception:
                    self._last_send_ok = False
                    return False
        deadline = time.monotonic() + max(0.0, timeout)
        while True:
            try:
                if all(int(motor.get_response_count()) == 0 for motor in motors):
                    return True
            except Exception:
                self._last_send_ok = False
                return False
            if time.monotonic() >= deadline:
                return False
            time.sleep(0.001)

    def get_spd(self, axis: int | str) -> float:
        """Joint speed in deg/s (zero offset does not affect speed)."""
        return math.degrees(float(self._motor(axis).get_motor_spd()))

    def get_joint_deg(self, axis: int | str) -> float:
        index = _axis_index(axis)
        motor = self._motor_at(index)
        return self._robot_deg(index, float(motor.get_motor_pos()) * 180.0 / math.pi)

    def get_raw_joint_deg(self, axis: int | str) -> float:
        """Encoder angle without the software zero (diagnostics)."""
        return float(self._motor_at(_axis_index(axis)).get_motor_pos()) * 180.0 / math.pi

    def get_temp(self, axis: int | str) -> float:
        return float(self._motor(axis).get_motor_temperature())

    def get_error(self, axis: int | str) -> int:
        return int(self._motor(axis).get_error_id())

    def set_axis_gains(self, axis: int | str, kp: float, kd: float) -> None:
        """Set one axis's MIT gains; applied on the next control tick.

        ``kp`` and ``kd`` must be finite and >= 0 (ValueError otherwise).
        """
        index = _axis_index(axis)
        kp_f, kd_f = _validate_gains(kp, kd)
        with self._lock:
            self._kp[index] = kp_f
            self._kd[index] = kd_f

    def set_gains(self, kp: float, kd: float) -> None:
        """Set both axes' MIT gains; applied on the next control tick.

        ``kp`` and ``kd`` must be finite and >= 0 (ValueError otherwise).
        """
        kp_f, kd_f = _validate_gains(kp, kd)
        with self._lock:
            for index in range(2):
                self._kp[index] = kp_f
                self._kd[index] = kd_f

    def set_limits(self, axis: int | str, min_deg: float, max_deg: float) -> None:
        if min_deg > max_deg:
            raise ValueError("min_deg must be <= max_deg")
        index = _axis_index(axis)
        with self._lock:
            self._limit_min[index] = float(min_deg)
            self._limit_max[index] = float(max_deg)
            if self._enabled:
                lo = self._raw_rad(index, float(min_deg))
                hi = self._raw_rad(index, float(max_deg))
                if (self._final[index] < lo or self._final[index] > hi
                        or self._current[index] < lo or self._current[index] > hi):
                    motor = self._motors[index]
                    hold = float(motor.get_motor_pos()) if motor is not None else self._current[index]
                    self._final[index] = hold
                    self._current[index] = hold

    def clear_error(self, axis: int | str, *, confirm: bool = False) -> None:
        """Write operation. Requires ``confirm=True`` (user authorization)."""
        if not confirm:
            raise PermissionError("clear_error requires confirm=True (explicit authorization)")
        self._motor(axis).clear_motor_error()

    def set_zero(self, axis: int | str, *, confirm: bool = False) -> bool:
        """Write operation that changes the motor zero. Requires ``confirm=True``.

        Returns True when the command was sent successfully.  Does not wait for a
        0x7FF setup ACK (many LRO motors do not send one).
        """
        if not confirm:
            raise PermissionError("set_zero requires confirm=True (explicit authorization)")
        if self._enabled:
            raise RuntimeError("set_zero requires disabled motors; call disable() first")
        result = self._motor(axis).set_motor_zero()
        return True if result is None else bool(result)

    def diagnostics(self) -> dict[str, Any]:
        """Read-only control-loop diagnostics snapshot (compatible with old callers)."""
        now = time.monotonic()
        last = self._control_last_tick_at
        age_ms = int((now - last) * 1000.0) if last > 0.0 else -1
        if age_ms < 0 and last > 0.0:
            age_ms = 0
        thread = self._thread
        alive = bool(
            self._running
            and thread is not None
            and thread.is_alive()
            and 0 <= age_ms <= 1500
        )
        return {
            "control_loop_alive": alive,
            "control_age_ms": age_ms,
            "control_ticks": int(self._control_ticks),
            "mit_frame_count": int(self._mit_frame_count),
            "last_send_ok": bool(self._last_send_ok),
        }

    # ------------------------------------------------------------------
    # Internals
    # ------------------------------------------------------------------

    def _require_enabled(self) -> None:
        if not self._enabled:
            raise RuntimeError("head motors are not enabled: call init_motors(enable=True) or enable()")

    def _motor(self, axis: int | str) -> Any:
        return self._motor_at(_axis_index(axis))

    def _motor_at(self, index: int) -> Any:
        motor = self._motors[index]
        if motor is None:
            raise RuntimeError("head motors not initialized: call init_motors() first")
        return motor

    def _create_motors(self) -> None:
        if self._motors[0] is not None and self._motors[1] is not None:
            return
        self._release_motors()
        created: list[Any] = []
        try:
            for motor_id in self._ids:
                created.append(self._factory(
                    motor_id=motor_id,
                    interface_type=self.interface_type,
                    interface=self.can_interface,
                    motor_type="LRO",
                    motor_model=LRO_MODEL_5550,
                    master_id_offset=0,
                    motor_zero_offset=0.0,
                ))
        except Exception:
            created.clear()
            raise
        self._motors = [created[0], created[1]]

    @staticmethod
    def _unlock_motors_safely(motors) -> None:
        for motor in motors:
            if motor is None:
                continue
            try:
                motor.unlock_motor()
            except Exception:
                pass

    def _release_motors(self) -> None:
        with self._lock:
            self._motors = [None, None]
            self._opened = False
            self._enabled = False

    def _wait_feedback(self, timeout: float) -> None:
        motors = [motor for motor in self._motors if motor is not None]
        if not motors:
            return
        # LRO's first refresh only switches the local control mode; set MIT
        # explicitly so the query frame is actually sent.
        if motors_py is not None:
            for motor in motors:
                motor.set_motor_control_mode(motors_py.MotorControlMode.MIT)
        for motor in motors:
            motor.refresh_motor_status()
        deadline = time.monotonic() + max(0.0, timeout)
        while time.monotonic() < deadline:
            if all(int(motor.get_response_count()) == 0 for motor in motors):
                return
            time.sleep(0.001)
        if any(int(motor.get_response_count()) != 0 for motor in motors):
            # Callers own cleanup: enable()/init_motors() must still be able to
            # unlock the same motor objects after a feedback timeout.
            raise RuntimeError("head motor feedback timeout")

    def _start_control(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._running = True
        self._thread = threading.Thread(target=self._control_loop, name="head-control", daemon=True)
        self._thread.start()

    def _stop_control(self) -> None:
        self._running = False
        thread = self._thread
        self._thread = None
        if thread and thread.is_alive():
            thread.join(timeout=1.0)

    def _control_loop(self) -> None:
        next_release = time.monotonic()
        refresh_tick = 0
        while self._running:
            next_release += self._dt
            self._control_last_tick_at = time.monotonic()
            self._control_ticks += 1
            commands: list[tuple[Any, float, float, float]] = []
            with self._lock:
                if self._enabled:
                    for i, motor in enumerate(self._motors):
                        if motor is None:
                            continue
                        step = math.radians(self._speed[i]) * self._dt
                        self._current[i] = step_towards(self._current[i], self._final[i], step)
                        commands.append((motor, self._current[i], self._kp[i], self._kd[i]))
            if commands:
                send_ok = True
                for motor, position, kp, kd in commands:
                    try:
                        result = motor.motor_mit_cmd(position, 0.0, kp, kd, 0.0)
                        if result is False:
                            send_ok = False
                        try:
                            if int(motor.get_response_count()) > FEEDBACK_STALE_COUNT:
                                send_ok = False
                        except Exception:
                            send_ok = False
                    except Exception:
                        send_ok = False
                    self._mit_frame_count += 1
                self._last_send_ok = send_ok
                refresh_tick += 1
                if refresh_tick >= 25:
                    refresh_tick = 0
                    motor = self._motors[self._refresh_index]
                    self._refresh_index ^= 1
                    if motor is not None:
                        # Guard against colliding with the regular MIT frames and
                        # the motor's feedback; back-to-back refresh frames can
                        # push classic CAN TEC into ERROR-PASSIVE.
                        time.sleep(0.001)
                        try:
                            motor.refresh_motor_status()
                        except Exception:
                            self._last_send_ok = False

            now = time.monotonic()
            if now > next_release:
                next_release = now
            time.sleep(max(0.0, next_release - now))
