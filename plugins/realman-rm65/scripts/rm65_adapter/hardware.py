"""RealMan RM65/RM65-B with an EG2-4C2 on the native gripper protocol."""

from collections.abc import Callable, Iterable
import math
from numbers import Integral, Real


# RealMan RM65 series absolute joint ranges, in SDK order (J1 to J6).
_JOINT_LIMIT_DEG = (178.0, 130.0, 135.0, 178.0, 128.0, 360.0)
_GRIPPER_TIMEOUT_S = 5


class HardwareError(RuntimeError):
    """An SDK status or invalid hardware response."""

    def __init__(self, operation: str, detail: str, code: int | None = None):
        super().__init__(f"{operation}: {detail}")
        self.operation = operation
        self.code = code


def _make_sdk():
    try:
        from Robotic_Arm.rm_robot_interface import RoboticArm, rm_thread_mode_e
    except (ImportError, OSError) as error:
        raise HardwareError(
            "load SDK",
            "install RealMan's Robotic_Arm SDK for this platform",
        ) from error
    return RoboticArm(rm_thread_mode_e.RM_TRIPLE_MODE_E)


def _check_status(operation: str, status: int) -> None:
    if isinstance(status, bool) or not isinstance(status, Integral):
        raise HardwareError(operation, f"invalid SDK status {status!r}")
    if status != 0:
        raise HardwareError(operation, f"SDK returned {status}", int(status))


def _read_state(operation: str, response: tuple[int, dict]) -> dict:
    status, state = response
    _check_status(operation, status)
    if not isinstance(state, dict):
        raise HardwareError(operation, "expected an SDK state dictionary")
    return state


def _in_range(name: str, value: int, minimum: int, maximum: int) -> int:
    if (
        isinstance(value, bool)
        or not isinstance(value, Integral)
        or not minimum <= value <= maximum
    ):
        raise ValueError(f"{name} must be an integer in [{minimum}, {maximum}]")
    return int(value)


def _finite(value: Real) -> bool:
    return isinstance(value, Real) and not isinstance(value, bool) and math.isfinite(value)


def _joint_values(values: Iterable[float]) -> tuple[float, ...]:
    try:
        joints = tuple(values)
    except TypeError as error:
        raise ValueError("expected six finite joint angles") from error
    if len(joints) != len(_JOINT_LIMIT_DEG) or not all(map(_finite, joints)):
        raise ValueError("expected six finite joint angles")
    return joints


class HardwareRM65:
    """Explicit, read-only by default SDK connection with no automatic motion."""

    def __init__(
        self,
        host: str,
        port: int = 8080,
        enable_motion: bool = False,
        sdk_factory: Callable[[], object] | None = None,
    ):
        if not isinstance(host, str) or not host.strip():
            raise ValueError("an explicit robot host is required")
        if not isinstance(enable_motion, bool):
            raise ValueError("enable_motion must be a boolean")
        self._host = host.strip()
        self._port = _in_range("port", port, 1, 65535)
        self._enable_motion = enable_motion
        self._sdk_factory = _make_sdk if sdk_factory is None else sdk_factory
        self._sdk = None
        self._model = None

    @property
    def model(self) -> str | None:
        return self._model

    def connect(self):
        """Open the explicitly addressed controller and verify its identity."""
        if self._model is not None:
            return self
        if self._sdk is not None:
            raise HardwareError("connect", "close the previous SDK connection first")
        sdk = self._sdk_factory()
        handle = sdk.rm_create_robot_arm(self._host, self._port)
        handle_id = getattr(handle, "id", None)
        if not isinstance(handle_id, Integral) or handle_id <= 0:
            raise HardwareError("rm_create_robot_arm", f"invalid handle ID {handle_id!r}")
        self._sdk = sdk
        try:
            info = _read_state("rm_get_robot_info", sdk.rm_get_robot_info())
            model = info.get("arm_model")
            model_key = str(model).upper().replace("_", "").replace("-", "")
            if info.get("arm_dof") != 6 or model_key not in {"RM65", "RM65B"}:
                raise HardwareError(
                    "rm_get_robot_info",
                    f"expected six-axis RM65/RM65-B, received {model!r} with "
                    f"{info.get('arm_dof')!r} axes",
                )
        except BaseException as setup_error:
            try:
                self.close()
            except Exception as close_error:
                raise setup_error from close_error
            raise
        self._model = "RM65-B" if model_key == "RM65B" else "RM65"
        return self

    def __enter__(self):
        return self.connect()

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.close()

    def close(self) -> None:
        """Disconnect without issuing an arm or gripper motion command."""
        self._model = None
        if self._sdk is not None:
            _check_status("rm_delete_robot_arm", self._sdk.rm_delete_robot_arm())
            self._sdk = None

    def _connected_sdk(self):
        if self._model is None:
            raise HardwareError("connection", "open a verified controller with connect() first")
        return self._sdk

    def _motion_sdk(self):
        if not self._enable_motion:
            raise PermissionError("hardware is read-only; explicitly enable motion first")
        return self._connected_sdk()

    def read(self) -> dict:
        """Read joint angles in radians and the measured opening on a 0–1 scale."""
        sdk = self._connected_sdk()
        arm = _read_state("rm_get_current_arm_state", sdk.rm_get_current_arm_state())
        try:
            joints = _joint_values(arm.get("joint"))
        except ValueError as error:
            raise HardwareError("rm_get_current_arm_state", str(error)) from error

        gripper = _read_state("rm_get_gripper_state", sdk.rm_get_gripper_state())
        if gripper.get("status") != 1 or gripper.get("error") != 0:
            raise HardwareError(
                "rm_get_gripper_state",
                f"gripper offline or faulted: status={gripper.get('status')!r}, "
                f"error={gripper.get('error')!r}",
            )
        try:
            opening = _in_range("gripper actpos", gripper.get("actpos"), 0, 1000)
        except ValueError as error:
            raise HardwareError("rm_get_gripper_state", str(error)) from error
        return {
            "joint_rad": tuple(math.radians(joint) for joint in joints),
            "gripper_open": opening / 1000.0,
        }

    def move_joints(self, joint_rad: Iterable[float], speed: int = 10) -> None:
        """Send one blocking joint-space move. Speed is a percentage from 1 to 100."""
        sdk = self._motion_sdk()
        speed = _in_range("joint speed", speed, 1, 100)
        joints = _joint_values(joint_rad)
        for index, (joint, limit) in enumerate(zip(joints, _JOINT_LIMIT_DEG), start=1):
            if abs(joint) > math.radians(limit):
                raise ValueError(f"joint {index} exceeds the RM65 limit of ±{limit:g} degrees")
        degrees = [math.degrees(joint) for joint in joints]
        _check_status("rm_movej", sdk.rm_movej(degrees, speed, 0, 0, 1))

    def set_gripper(self, open_fraction: float) -> None:
        """Set the opening fraction, with 0 closed and 1 open."""
        sdk = self._motion_sdk()
        if not _finite(open_fraction) or not 0.0 <= open_fraction <= 1.0:
            raise ValueError("gripper opening must be a finite fraction in [0, 1]")
        # RealMan permits 0 in measured actpos but requires command positions 1–1000.
        position = max(1, round(open_fraction * 1000))
        _check_status(
            "rm_set_gripper_position",
            sdk.rm_set_gripper_position(position, True, _GRIPPER_TIMEOUT_S),
        )

    def grasp(self, speed: int = 100, force: int = 100) -> None:
        """Perform a force-controlled grasp at native speed and force settings."""
        sdk = self._motion_sdk()
        speed = _in_range("gripper speed", speed, 1, 1000)
        force = _in_range("gripper force", force, 50, 1000)
        _check_status(
            "rm_set_gripper_pick",
            sdk.rm_set_gripper_pick(speed, force, True, _GRIPPER_TIMEOUT_S),
        )

    def release(self, speed: int = 100) -> None:
        """Release the gripper at the specified native speed."""
        sdk = self._motion_sdk()
        speed = _in_range("gripper speed", speed, 1, 1000)
        _check_status(
            "rm_set_gripper_release",
            sdk.rm_set_gripper_release(speed, True, _GRIPPER_TIMEOUT_S),
        )
