"""Standalone RM65 bridge for the public Playground follower tables."""

from collections.abc import Mapping
import math
from numbers import Integral, Real
from threading import RLock
import time
from types import MappingProxyType
from typing import Protocol


ARM_JOINTS = tuple(f"joint{i}" for i in range(1, 7))
JOINTS = (*ARM_JOINTS, "gripper")
JOINT_POSITION_KEYS = MappingProxyType({joint: f"follower/joint_position/{joint}" for joint in JOINTS})
GOAL_POSITION_KEYS = MappingProxyType({joint: f"follower/goal_position/{joint}" for joint in JOINTS})
COMMAND_TIMESTAMP_KEY = "follower/command_timestamp"


class Backend(Protocol):
    """The backend owns SDK unit conversions and connection lifecycle."""

    def read(self) -> Mapping[str, object]: ...

    def move_joints(self, joint_rad: tuple[float, ...], speed: int = 10) -> None: ...

    def set_gripper(self, open_fraction: float) -> None: ...

    def close(self) -> None: ...


class PartialCommandError(RuntimeError):
    """The backend accepted the arm call but the gripper command failed."""


def _scalar(value, field):
    if getattr(value, "shape", None) == ():
        value = value.item()
    if isinstance(value, bool) or not isinstance(value, Real) or not math.isfinite(value):
        raise ValueError(f"{field} must be a finite scalar")
    return float(value)


def _arm_values(values):
    try:
        joints = tuple(values)
    except TypeError as exc:
        raise ValueError("joint_rad must contain six values") from exc
    if len(joints) != len(ARM_JOINTS):
        raise ValueError("joint_rad must contain six values")
    return tuple(_scalar(value, joint) for joint, value in zip(ARM_JOINTS, joints, strict=True))


def _openness(value):
    value = _scalar(value, "gripper opening")
    if not 0.0 <= value <= 1.0:
        raise ValueError("gripper opening must be between 0 and 1")
    return value


def _validate_limits(limits):
    if limits is None:
        return None
    bounds = tuple(limits)
    if len(bounds) != len(ARM_JOINTS):
        raise ValueError("joint_limits_rad must contain six (lower, upper) pairs")
    result = []
    for joint, pair in zip(ARM_JOINTS, bounds, strict=True):
        lower, upper = pair
        lower = _scalar(lower, f"{joint} lower bound")
        upper = _scalar(upper, f"{joint} upper bound")
        if lower >= upper:
            raise ValueError(f"{joint} lower bound must be below its upper bound")
        result.append((lower, upper))
    return tuple(result)


class RM65FollowerDevice:
    """Scalar REAF follower channels with six radian joints and normalized jaws.

    When NumPy is installed, measurements use the upstream float32 and int64
    dtypes. The spec methods additionally use the upstream dm-env dependency.
    """

    name = "follower"

    def __init__(self, backend: Backend, *, allow_motion=False, joint_limits_rad=None, speed=10):
        if not isinstance(allow_motion, bool):
            raise TypeError("allow_motion must be a boolean")
        if isinstance(speed, bool) or not isinstance(speed, Integral) or not 1 <= speed <= 100:
            raise ValueError("speed must be an integer percentage from 1 to 100")
        self._joint_limits = _validate_limits(joint_limits_rad)
        if allow_motion and self._joint_limits is None:
            raise ValueError("Provide six configured joint limits before enabling motion")
        self._backend = backend
        self._allow_motion = allow_motion
        self._last_command_ns = 0
        self._speed = int(speed)
        self._closed = False
        self._lock = RLock()

    def measurements_spec(self):
        from dm_env import specs

        return {
            **{key: specs.Array(shape=(), dtype="float32") for key in JOINT_POSITION_KEYS.values()},
            COMMAND_TIMESTAMP_KEY: specs.Array(shape=(), dtype="int64"),
        }

    def commands_spec(self):
        from dm_env import specs

        if self._joint_limits is None:
            return {}
        bounds = (*self._joint_limits, (0.0, 1.0))
        return {
            key: specs.BoundedArray(shape=(), dtype="float32", minimum=lower, maximum=upper)
            for key, (lower, upper) in zip(GOAL_POSITION_KEYS.values(), bounds, strict=True)
        }

    def _require_open(self):
        if self._closed:
            raise RuntimeError("RM65 follower device is closed")

    def get_measurements(self):
        with self._lock:
            self._require_open()
            state = self._backend.read()
            joints = _arm_values(state["joint_rad"])
            values = (*joints, _openness(state["gripper_open"]))
            try:
                from numpy import float32, int64
            except ModuleNotFoundError as exc:
                if exc.name != "numpy":
                    raise
                float32, int64 = float, int
            return {
                **{key: float32(value) for key, value in zip(JOINT_POSITION_KEYS.values(), values, strict=True)},
                COMMAND_TIMESTAMP_KEY: int64(self._last_command_ns),
            }

    def set_commands(self, commands: Mapping[str, object]):
        with self._lock:
            self._require_open()
            if not isinstance(commands, Mapping):
                raise TypeError("Follower commands must be a mapping")
            if not commands:
                return
            if not self._allow_motion:
                raise PermissionError("RM65 device motion is disabled")

            expected = set(GOAL_POSITION_KEYS.values())
            received = set(commands)
            if received != expected:
                missing = sorted(expected - received)
                unknown = sorted(map(str, received - expected))
                raise ValueError(f"Invalid follower command table (missing={missing}, unknown={unknown})")
            joints = _arm_values(commands[GOAL_POSITION_KEYS[joint]] for joint in ARM_JOINTS)
            opening = _openness(commands[GOAL_POSITION_KEYS["gripper"]])
            for joint, value, (lower, upper) in zip(ARM_JOINTS, joints, self._joint_limits, strict=True):
                if not lower <= value <= upper:
                    raise ValueError(f"{joint} target is outside the configured radian bounds")

            set_targets = getattr(self._backend, "set_targets", None)
            if callable(set_targets):
                set_targets(joints, opening, speed=self._speed)
            else:
                self._backend.move_joints(joints, speed=self._speed)
                try:
                    self._backend.set_gripper(opening)
                except Exception as exc:
                    raise PartialCommandError("Arm target was accepted before the gripper command failed") from exc
            self._last_command_ns = time.time_ns()

    def close(self):
        with self._lock:
            if self._closed:
                return
            self._closed = True
            self._backend.close()


class RM65DeviceLayer:
    """Synchronous follower bridge with the Playground DeviceLayer step surface."""

    def __init__(self, backend: Backend, *, allow_motion=False, joint_limits_rad=None, speed=10):
        self.follower = RM65FollowerDevice(
            backend, allow_motion=allow_motion, joint_limits_rad=joint_limits_rad, speed=speed,
        )
        self._stepping = False
        self._lock = RLock()

    def measurements_spec(self):
        return self.follower.measurements_spec()

    def commands_spec(self):
        return self.follower.commands_spec()

    def begin_stepping(self):
        with self._lock:
            measurements = self.follower.get_measurements()
            self._stepping = True
            return measurements

    def step(self, commands: Mapping[str, object]):
        with self._lock:
            if not self._stepping:
                raise RuntimeError("Call begin_stepping() before stepping the RM65 bridge")
            self.follower.set_commands(commands)
            return self.follower.get_measurements()

    def end_stepping(self):
        with self._lock:
            self._stepping = False

    def close(self):
        with self._lock:
            self.end_stepping()
            self.follower.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
