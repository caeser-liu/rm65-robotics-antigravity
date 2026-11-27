"""MuJoCo RM65-B arm with an approximate one-command parallel jaw."""

from collections.abc import Iterable
import math
from numbers import Integral, Real
from pathlib import Path
import xml.etree.ElementTree as ET


JOINT_NAMES = tuple(f"joint_{index}" for index in range(1, 7))
CONTROL_PERIOD_S = 0.02
MAX_GRIPPER_OPEN_M = 0.07
_JAW_NAMES = ("rm65_jaw_left", "rm65_jaw_right")
_JAW_ACTUATOR = "rm65_gripper_servo"
_FULL_SPEED_RAD_S = math.pi


def _finite(value: float) -> bool:
    return isinstance(value, Real) and not isinstance(value, bool) and math.isfinite(value)


def _mesh_path(urdf: Path, filename: str) -> Path:
    if filename.startswith("package://"):
        package, separator, relative = filename.removeprefix("package://").partition("/")
        if not separator or package not in {"RM65", "RM65-B"}:
            raise ValueError(f"unrecognized RM65 URDF mesh package {filename!r}")
        package_root = urdf.parent.parent
        path = (package_root / relative).resolve()
        if not path.is_relative_to(package_root):
            raise ValueError(f"mesh is outside the model package: {filename!r}")
        return path
    return urdf.parent / filename


def _load_arm(urdf: Path, mujoco):
    root = ET.parse(urdf).getroot()
    if root.tag != "robot" or root.get("name") not in {"RM65", "RM65-B"}:
        raise ValueError("expected a standard RM65 or RM65-B URDF")
    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    arm_joints = {name for name, joint in joints.items() if joint.get("type") != "fixed"}
    if arm_joints != set(JOINT_NAMES) or any(
        joints[name].get("type") != "revolute" for name in JOINT_NAMES
    ):
        raise ValueError("expected the six revolute joints joint_1 through joint_6")
    for index, name in enumerate(JOINT_NAMES, start=1):
        child = joints[name].find("child")
        parent = joints[name].find("parent")
        previous_link = "base_link" if index == 1 else f"link_{index - 1}"
        if (
            child is None or child.get("link") != f"link_{index}"
            or parent is None or parent.get("link") != previous_link
        ):
            raise ValueError(f"{name} does not follow the RM65 base_link to link_6 chain")

    extension = root.find("mujoco")
    if extension is None:
        extension = ET.SubElement(root, "mujoco")
    compiler = extension.find("compiler")
    if compiler is None:
        compiler = ET.SubElement(extension, "compiler")
    compiler.set("discardvisual", "false")
    compiler.set("fusestatic", "false")
    compiler.attrib.pop("meshdir", None)

    filenames = {}
    assets = {}
    for mesh in root.iter("mesh"):
        original = mesh.attrib["filename"]
        if original not in filenames:
            path = _mesh_path(urdf, original)
            name = f"rm65_mesh_{len(filenames)}{path.suffix.lower()}"
            if not path.is_file():
                raise FileNotFoundError(f"RM65 mesh {original!r} was not found at {path}")
            filenames[original] = name
            assets[name] = path.read_bytes()
        mesh.set("filename", filenames[original])
    return mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"), assets=assets)


def _position_servo(spec, mujoco, name, joint, kp, kv, bounds, force_limit):
    actuator = spec.add_actuator(
        name=name,
        trntype=mujoco.mjtTrn.mjTRN_JOINT,
        target=joint,
        ctrllimited=mujoco.mjtLimited.mjLIMITED_TRUE,
        ctrlrange=bounds,
        forcelimited=mujoco.mjtLimited.mjLIMITED_TRUE,
        forcerange=(-force_limit, force_limit),
    )
    actuator.set_to_position(kp=kp, kv=kv)


def _add_gripper(spec, mujoco):
    """Attach a simple rigid housing and coupled sliding jaws in flange coordinates."""
    box = mujoco.mjtGeom.mjGEOM_BOX
    tool = spec.body("link_6").add_body(name="rm65_gripper", gravcomp=1)
    tool.add_geom(
        name="rm65_gripper_housing", type=box, size=(0.044, 0.024, 0.025),
        pos=(0, 0, 0.032), mass=0.25, rgba=(0.2, 0.25, 0.3, 1),
    )
    tool.add_site(name="rm65_gripper_center", pos=(0, 0, 0.09), size=(0.004, 0.004, 0.004))
    travel = MAX_GRIPPER_OPEN_M / 2
    for side, name in zip((-1, 1), _JAW_NAMES, strict=True):
        finger = tool.add_body(name=f"{name}_body", pos=(side * 0.006, 0, 0.089), gravcomp=1)
        finger.add_geom(
            name=f"{name}_pad", type=box, size=(0.006, 0.016, 0.025),
            mass=0.03, friction=(0.9, 0.005, 0.0001), rgba=(0.35, 0.4, 0.45, 1),
        )
        finger.add_joint(
            name=name, type=mujoco.mjtJoint.mjJNT_SLIDE, axis=(side, 0, 0),
            range=(0, travel), limited=mujoco.mjtLimited.mjLIMITED_TRUE, damping=0.3,
        )
    spec.add_equality(
        name="rm65_jaw_coupling", type=mujoco.mjtEq.mjEQ_JOINT,
        objtype=mujoco.mjtObj.mjOBJ_JOINT, name1=_JAW_NAMES[1], name2=_JAW_NAMES[0],
        data=(0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 1),
    )
    _position_servo(spec, mujoco, _JAW_ACTUATOR, _JAW_NAMES[0], 750, 8, (0, travel), 25)


class SimRM65:
    """Local fixed-base simulation using a caller-supplied RealMan RM65-B URDF."""

    def __init__(self, urdf: str | Path, *, timestep: float = 0.002):
        if not _finite(timestep) or timestep <= 0:
            raise ValueError("timestep must be positive")
        self._timestep = float(timestep)
        self._steps(CONTROL_PERIOD_S)
        try:
            import mujoco
        except ImportError as error:
            raise RuntimeError("install the MuJoCo simulation dependency") from error
        self._mujoco = mujoco
        spec = _load_arm(Path(urdf).expanduser().resolve(strict=True), mujoco)
        spec.option.timestep = timestep
        spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        spec.worldbody.add_geom(
            name="rm65_floor", type=mujoco.mjtGeom.mjGEOM_PLANE,
            pos=(0, 0, -0.005), size=(1.2, 1.2, 0.1), rgba=(0.38, 0.4, 0.42, 1),
        )
        for index, name in enumerate(JOINT_NAMES, start=1):
            spec.body(f"link_{index}").gravcomp = 1
            _position_servo(spec, mujoco, f"rm65_{name}_servo", name, 180, 18, spec.joint(name).range, 45)
        _add_gripper(spec, mujoco)
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self._joints = tuple(self.model.joint(name).qposadr[0] for name in JOINT_NAMES)
        self._jaws = tuple(self.model.joint(name).qposadr[0] for name in _JAW_NAMES)
        self._actuators = [self.model.actuator(f"rm65_{name}_servo").id for name in JOINT_NAMES]
        self._gripper = self.model.actuator(_JAW_ACTUATOR).id
        self.joint_limits_rad = tuple(
            tuple(float(limit) for limit in self.model.joint(name).range) for name in JOINT_NAMES
        )
        self._joint_target = tuple(float(self.data.qpos[address]) for address in self._joints)
        self._speed = 10
        self._closed = False
        self.data.ctrl[self._actuators] = self._joint_target
        for jaw in self._jaws:
            self.data.qpos[jaw] = MAX_GRIPPER_OPEN_M / 2
        self.data.ctrl[self._gripper] = MAX_GRIPPER_OPEN_M / 2
        mujoco.mj_forward(self.model, self.data)

    def __enter__(self):
        self._check_open()
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.close()

    def close(self) -> None:
        """Close the backend; this local simulation owns no hardware connection."""
        self._closed = True

    def _check_open(self) -> None:
        if self._closed:
            raise RuntimeError("the RM65 simulation is closed")

    def _steps(self, duration_s: float) -> int:
        if not _finite(duration_s) or duration_s <= 0:
            raise ValueError("duration must be positive")
        steps = round(duration_s / self._timestep)
        if steps < 1 or not math.isclose(steps * self._timestep, duration_s, abs_tol=1e-12):
            raise ValueError("duration must be a multiple of the physics timestep")
        return steps

    def read(self) -> dict:
        """Return measured joint angles in radians and bilateral opening fraction."""
        self._check_open()
        opening = sum(self.data.qpos[address] for address in self._jaws) / MAX_GRIPPER_OPEN_M
        joints = tuple(float(self.data.qpos[address]) for address in self._joints)
        if not math.isfinite(opening) or not all(map(math.isfinite, joints)):
            raise RuntimeError("MuJoCo reported non-finite RM65 state")
        return {"joint_rad": joints, "gripper_open": max(0.0, min(1.0, float(opening)))}

    def move_joints(self, joint_rad: Iterable[float], speed: int = 10) -> None:
        """Set six joint targets in SDK order and advance one 20 ms simulated frame."""
        self._check_open()
        self._joint_target = self._validate_joints(joint_rad, speed)
        self._speed = speed
        self.advance()

    def _validate_joints(self, joint_rad, speed):
        if isinstance(speed, bool) or not isinstance(speed, Integral) or not 1 <= speed <= 100:
            raise ValueError("joint speed must be an integer in [1, 100]")
        try:
            targets = tuple(joint_rad)
        except TypeError as error:
            raise ValueError("expected six finite joint angles in radians") from error
        if len(targets) != len(JOINT_NAMES) or not all(map(_finite, targets)):
            raise ValueError("expected six finite joint angles in radians")
        for name, value, (lower, upper) in zip(JOINT_NAMES, targets, self.joint_limits_rad, strict=True):
            if not lower <= value <= upper:
                raise ValueError(f"{name} lies outside [{lower:g}, {upper:g}] radians")
        return targets

    def set_gripper(self, open_fraction: float) -> None:
        """Set one normalized jaw target and advance one 20 ms simulated frame."""
        self._check_open()
        self.data.ctrl[self._gripper] = self._gripper_target(open_fraction)
        self.advance()

    @staticmethod
    def _gripper_target(open_fraction):
        if not _finite(open_fraction) or not 0 <= open_fraction <= 1:
            raise ValueError("gripper opening must be a finite fraction in [0, 1]")
        return open_fraction * MAX_GRIPPER_OPEN_M / 2

    def set_targets(self, joint_rad: Iterable[float], open_fraction: float, speed: int = 10) -> None:
        """Validate and apply both references in the same 20 ms simulated frame."""
        self._check_open()
        joint_target = self._validate_joints(joint_rad, speed)
        gripper_target = self._gripper_target(open_fraction)
        self._joint_target = joint_target
        self._speed = speed
        self.data.ctrl[self._gripper] = gripper_target
        self.advance()

    def advance(self, duration_s: float = CONTROL_PERIOD_S) -> None:
        """Advance actual MuJoCo dynamics by a multiple of the physics timestep."""
        self._check_open()
        start = self.data.time
        max_delta = _FULL_SPEED_RAD_S * self._speed / 100 * self._timestep
        for _ in range(self._steps(duration_s)):
            for actuator, target in zip(self._actuators, self._joint_target, strict=True):
                remaining = target - self.data.ctrl[actuator]
                self.data.ctrl[actuator] += max(-max_delta, min(max_delta, remaining))
            self._mujoco.mj_step(self.model, self.data)
        if not math.isclose(self.data.time, start + duration_s, abs_tol=1e-9):
            raise RuntimeError("MuJoCo reset the RM65 simulation clock during a step")
