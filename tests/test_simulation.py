import importlib.util
import math
import os
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
import xml.etree.ElementTree as ET


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "plugins/realman-rm65/scripts"))

from rm65_adapter.simulation import CONTROL_PERIOD_S, JOINT_NAMES, SimRM65


def _write_fixture(path, robot_name="RM65-B"):
    robot = ET.Element("robot", name=robot_name)
    links = ("base_link", *(f"link_{index}" for index in range(1, 7)))
    for name in links:
        link = ET.SubElement(robot, "link", name=name)
        inertial = ET.SubElement(link, "inertial")
        ET.SubElement(inertial, "mass", value="0.12")
        ET.SubElement(inertial, "inertia", ixx="0.0003", ixy="0", ixz="0",
                      iyy="0.0003", iyz="0", izz="0.0003")
        collision = ET.SubElement(link, "collision")
        geometry = ET.SubElement(collision, "geometry")
        ET.SubElement(geometry, "sphere", radius="0.018")
    axes = ("0 0 1", "0 1 0", "0 1 0", "1 0 0", "0 1 0", "1 0 0")
    for index, name in enumerate(JOINT_NAMES):
        joint = ET.SubElement(robot, "joint", name=name, type="revolute")
        ET.SubElement(joint, "parent", link=links[index])
        ET.SubElement(joint, "child", link=links[index + 1])
        ET.SubElement(joint, "origin", xyz="0 0 0.13")
        ET.SubElement(joint, "axis", xyz=axes[index])
        ET.SubElement(joint, "limit", lower="-2", upper="2", effort="25", velocity="2")
    ET.ElementTree(robot).write(path, encoding="utf-8")


@unittest.skipUnless(importlib.util.find_spec("mujoco"), "install the simulation extra")
class SimulationTests(unittest.TestCase):
    def setUp(self):
        self.directory = TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name) / "RM65-B.urdf"
        _write_fixture(self.path)

    def test_control_uses_native_joints_and_measured_gap(self):
        with SimRM65(self.path) as arm:
            self.assertEqual(arm.joint_limits_rad, ((-2.0, 2.0),) * 6)
            self.assertEqual(arm.model.nu, 7)
            self.assertEqual(arm.model.neq, 1)
            self.assertEqual(arm.read(), {"joint_rad": (0.0,) * 6, "gripper_open": 1.0})
            targets = (0.1, -0.14, 0.09, -0.04, 0.05, -0.06)
            arm.set_targets(targets, 0.25, speed=30)
            self.assertAlmostEqual(arm.data.time, CONTROL_PERIOD_S)
            self.assertNotEqual(arm.read()["joint_rad"], targets)
            arm.advance(1.2)
            measured = arm.read()
            for target, actual in zip(targets, measured["joint_rad"], strict=True):
                self.assertAlmostEqual(target, actual, delta=0.002)
            self.assertAlmostEqual(measured["gripper_open"], 0.25, delta=0.002)
            left = arm.data.geom("rm65_jaw_left_pad").xpos
            right = arm.data.geom("rm65_jaw_right_pad").xpos
            self.assertAlmostEqual(math.dist(left, right) - 0.012, 0.25 * 0.07, delta=0.0002)
            arm.set_gripper(0)
            arm.advance(0.6)
            self.assertAlmostEqual(arm.read()["gripper_open"], 0.0, delta=0.002)
            arm.set_gripper(1)
            arm.advance(0.6)
            self.assertAlmostEqual(arm.read()["gripper_open"], 1.0, delta=0.002)
            self.assertFalse(arm.data.warning.number.any())

    def test_rejects_bad_references_without_advancing(self):
        with SimRM65(self.path) as arm:
            before = arm.read()
            for joints in ((0.0,) * 5, (float("nan"),) * 6, (3.0,) * 6):
                with self.subTest(joints=joints), self.assertRaises(ValueError):
                    arm.move_joints(joints)
            with self.assertRaises(ValueError):
                arm.move_joints((0.0,) * 6, speed=True)
            with self.assertRaises(ValueError):
                arm.set_targets((0.4,) * 6, 1.1)
            with self.assertRaises(ValueError):
                arm.advance(0.005)
            self.assertEqual(arm.data.time, 0.0)
            self.assertEqual(arm.read(), before)
            arm.advance()
            self.assertAlmostEqual(arm.read()["joint_rad"][0], 0.0)
        with self.assertRaises(RuntimeError):
            arm.read()

    def test_rejects_other_model_variant(self):
        _write_fixture(self.path, robot_name="RM65-6F")
        with self.assertRaisesRegex(ValueError, "standard RM65"):
            SimRM65(self.path)

    @unittest.skipUnless(os.environ.get("RM65_OFFICIAL_URDF"), "provide the official RM65-B URDF")
    def test_official_rm65_b_with_vendor_meshes(self):
        with SimRM65(os.environ["RM65_OFFICIAL_URDF"]) as arm:
            self.assertEqual(arm.model.nmesh, 7)
            self.assertEqual(arm.model.nq, 8)
            self.assertEqual(arm.joint_limits_rad[0], (-3.106, 3.106))
            targets = (0.13, -0.15, 0.12, -0.1, 0.07, -0.06)
            arm.set_targets(targets, 0.2, speed=10)
            arm.advance(1.6)
            state = arm.read()
            for target, actual in zip(targets, state["joint_rad"], strict=True):
                self.assertAlmostEqual(target, actual, delta=0.005)
            self.assertAlmostEqual(state["gripper_open"], 0.2, delta=0.002)
            self.assertFalse(arm.data.warning.number.any())
