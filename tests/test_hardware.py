import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "plugins/realman-rm65/scripts"))

from rm65_adapter.hardware import HardwareError, HardwareRM65


class FakeSDK:
    def __init__(self):
        self.calls = []
        self.handle_id = 2
        self.info_status = 0
        self.model = "RM_65"
        self.dof = 6
        self.arm_status = 0
        self.joints = [90, -45, 0, 10, 20, -30]
        self.gripper_status = 0
        self.gripper = {"status": 1, "error": 0, "actpos": 625}
        self.command_status = 0
        self.disconnect_status = 0

    def rm_create_robot_arm(self, host, port):
        self.calls.append(("create", host, port))
        return SimpleNamespace(id=self.handle_id)

    def rm_get_robot_info(self):
        self.calls.append(("model",))
        return self.info_status, {"arm_model": self.model, "arm_dof": self.dof}

    def rm_get_current_arm_state(self):
        self.calls.append(("arm",))
        return self.arm_status, {"joint": self.joints}

    def rm_get_gripper_state(self):
        self.calls.append(("read_gripper",))
        return self.gripper_status, self.gripper

    def rm_movej(self, degrees, speed, blend, connect, block):
        self.calls.append(("move", degrees, speed, blend, connect, block))
        return self.command_status

    def rm_set_gripper_position(self, position, block, timeout):
        self.calls.append(("position", position, block, timeout))
        return self.command_status

    def rm_set_gripper_pick(self, speed, force, block, timeout):
        self.calls.append(("grasp", speed, force, block, timeout))
        return self.command_status

    def rm_set_gripper_release(self, speed, block, timeout):
        self.calls.append(("release", speed, block, timeout))
        return self.command_status

    def rm_delete_robot_arm(self):
        self.calls.append(("delete",))
        return self.disconnect_status


class TestHardwareRM65(unittest.TestCase):
    def setUp(self):
        self.sdk = FakeSDK()

    def adapter(self, *, enable_motion=False):
        return HardwareRM65(
            "fake-controller.invalid",
            port=8090,
            enable_motion=enable_motion,
            sdk_factory=lambda: self.sdk,
        )

    def test_explicit_connection_and_measured_state(self):
        adapter = self.adapter()
        self.assertEqual(self.sdk.calls, [])
        with self.assertRaisesRegex(HardwareError, "connect"):
            adapter.read()
        with adapter as arm:
            state = arm.read()
            self.assertEqual(arm.model, "RM65")
            self.assertEqual(
                state,
                {"joint_rad": tuple(map(math.radians, self.sdk.joints)), "gripper_open": 0.625},
            )
            self.sdk.gripper["actpos"] = 0
            self.assertEqual(arm.read()["gripper_open"], 0.0)
            self.sdk.gripper["actpos"] = 1000
            self.assertEqual(arm.read()["gripper_open"], 1.0)
        adapter.close()
        self.assertIsNone(adapter.model)
        self.assertEqual(self.sdk.calls[0], ("create", "fake-controller.invalid", 8090))
        self.assertEqual(self.sdk.calls.count(("delete",)), 1)

    def test_default_blocks_all_motion_before_sdk(self):
        with self.adapter() as arm:
            calls_before = self.sdk.calls.copy()
            for action in (
                lambda: arm.move_joints([0.0] * 6),
                lambda: arm.set_gripper(1.0),
                arm.grasp,
                arm.release,
            ):
                with self.assertRaisesRegex(PermissionError, "read-only"):
                    action()
            self.assertEqual(self.sdk.calls, calls_before)

    def test_joint_and_gripper_unit_conversion(self):
        self.sdk.model = "RM65-B"
        with self.adapter(enable_motion=True) as arm:
            self.assertEqual(arm.model, "RM65-B")
            arm.move_joints((math.pi / 2, -math.pi / 4, 0, 0, 0, 2 * math.pi), speed=11)
            for position in (0.0, 0.5, 1.0):
                arm.set_gripper(position)
            arm.grasp(speed=35, force=50)
            arm.release(speed=21)
            self.assertEqual(arm.read()["gripper_open"], 0.625)
        self.assertEqual(
            self.sdk.calls[2:8],
            [
                ("move", [90.0, -45.0, 0.0, 0.0, 0.0, 360.0], 11, 0, 0, 1),
                ("position", 1, True, 5),
                ("position", 500, True, 5),
                ("position", 1000, True, 5),
                ("grasp", 35, 50, True, 5),
                ("release", 21, True, 5),
            ],
        )

    def test_out_of_range_and_malformed_commands_never_reach_sdk(self):
        with self.adapter(enable_motion=True) as arm:
            calls_before = self.sdk.calls.copy()
            invalid_commands = (
                lambda: arm.move_joints([0.0] * 5),
                lambda: arm.move_joints([0.0] * 7),
                lambda: arm.move_joints([0.0] * 5 + [float("nan")]),
                lambda: arm.move_joints([0.0, math.radians(130.1), 0.0, 0.0, 0.0, 0.0]),
                lambda: arm.move_joints([0.0] * 6, speed=0),
                lambda: arm.move_joints([0.0] * 6, speed=True),
                lambda: arm.set_gripper(-0.01),
                lambda: arm.set_gripper(1.01),
                lambda: arm.set_gripper(float("inf")),
                lambda: arm.set_gripper(True),
                lambda: arm.grasp(speed=1001),
                lambda: arm.grasp(force=49),
                lambda: arm.grasp(force=1001),
                lambda: arm.release(speed=0),
                lambda: arm.release(speed=10.5),
            )
            for index, action in enumerate(invalid_commands):
                with self.subTest(command=index), self.assertRaises(ValueError):
                    action()
            self.assertEqual(self.sdk.calls, calls_before)

    def test_wrong_robot_cleans_up(self):
        for model, dof in (("RM75", 6), ("RM65", 7), (None, 6)):
            with self.subTest(model=model, dof=dof):
                self.sdk.model = model
                self.sdk.dof = dof
                with self.assertRaisesRegex(HardwareError, "six-axis RM65"):
                    with self.adapter():
                        self.fail("unexpected acceptance of a different robot")
                self.assertEqual(self.sdk.calls[-1], ("delete",))

    def test_connection_and_model_sdk_errors(self):
        self.sdk.handle_id = -1
        with self.assertRaisesRegex(HardwareError, "invalid handle"):
            self.adapter().connect()
        self.assertEqual([call[0] for call in self.sdk.calls], ["create"])

        self.sdk.handle_id = 2
        self.sdk.info_status = -3
        with self.assertRaises(HardwareError) as error:
            self.adapter().connect()
        self.assertEqual(error.exception.operation, "rm_get_robot_info")
        self.assertEqual(error.exception.code, -3)
        self.assertEqual(self.sdk.calls[-1], ("delete",))

    def test_read_faults_and_bad_feedback_are_not_synthetic_state(self):
        with self.adapter() as arm:
            self.sdk.arm_status = -2
            with self.assertRaises(HardwareError) as error:
                arm.read()
            self.assertEqual(error.exception.code, -2)
            self.assertEqual(self.sdk.calls[-1], ("arm",))
            self.sdk.arm_status = 0
            self.sdk.joints = [0.0] * 7
            with self.assertRaisesRegex(HardwareError, "six finite joint angles"):
                arm.read()
            self.sdk.joints = [0.0] * 6
            self.sdk.gripper_status = -1
            with self.assertRaises(HardwareError) as error:
                arm.read()
            self.assertEqual(error.exception.code, -1)
            self.sdk.gripper_status = 0
            for state, detail in (
                ({"status": 0, "error": 0, "actpos": 0}, "offline"),
                ({"status": 1, "error": 4, "actpos": 0}, "faulted"),
                ({"status": 1, "error": 0, "actpos": -1}, "actpos"),
                ({"status": 1, "error": 0, "actpos": 1001}, "actpos"),
                ({"status": 1, "error": 0}, "actpos"),
            ):
                self.sdk.gripper = state
                with self.subTest(state=state), self.assertRaisesRegex(HardwareError, detail):
                    arm.read()

    def test_command_rejection_preserves_status_without_retry(self):
        self.sdk.command_status = -4
        with self.adapter(enable_motion=True) as arm:
            operations = (
                (lambda: arm.move_joints([0.0] * 6), "rm_movej"),
                (lambda: arm.set_gripper(0.25), "rm_set_gripper_position"),
                (arm.grasp, "rm_set_gripper_pick"),
                (arm.release, "rm_set_gripper_release"),
            )
            for action, operation in operations:
                call_count = len(self.sdk.calls)
                with self.subTest(operation=operation), self.assertRaises(HardwareError) as error:
                    action()
                self.assertEqual(error.exception.operation, operation)
                self.assertEqual(error.exception.code, -4)
                self.assertEqual(len(self.sdk.calls), call_count + 1)

    def test_failed_disconnect_blocks_commands_and_allows_cleanup_retry(self):
        arm = self.adapter(enable_motion=True).connect()
        self.sdk.disconnect_status = -1
        with self.assertRaisesRegex(HardwareError, "rm_delete_robot_arm"):
            arm.close()
        with self.assertRaisesRegex(HardwareError, "connection"):
            arm.release()
        with self.assertRaisesRegex(HardwareError, "previous SDK connection"):
            arm.connect()
        self.sdk.disconnect_status = 0
        arm.close()
        self.assertEqual(self.sdk.calls.count(("delete",)), 2)

    def test_explicit_host_and_boolean_motion_setting(self):
        for values in ({"host": ""}, {"host": "fake.invalid", "port": 0},
                       {"host": "fake.invalid", "enable_motion": "false"}):
            with self.subTest(values=values), self.assertRaises(ValueError):
                HardwareRM65(**values)


if __name__ == "__main__":
    unittest.main()
