"""Contract tests with a fake backend, with no SDK connection or motion."""

import importlib.util
import unittest
from unittest.mock import patch

from rm65_adapter.device_layer import (
    ARM_JOINTS,
    COMMAND_TIMESTAMP_KEY,
    GOAL_POSITION_KEYS,
    JOINT_POSITION_KEYS,
    PartialCommandError,
    RM65DeviceLayer,
    RM65FollowerDevice,
)


LIMITS = ((-1.0, 1.0),) * 6


class FakeBackend:
    def __init__(self):
        self.joints = (0.0,) * 6
        self.gripper = 0.75
        self.calls = []
        self.fail_arm = False
        self.fail_gripper = False

    def read(self):
        self.calls.append(("read",))
        return {"joint_rad": self.joints, "gripper_open": self.gripper}

    def move_joints(self, joint_rad, speed=10):
        self.calls.append(("move", joint_rad, speed))
        if self.fail_arm:
            raise RuntimeError("arm error")
        self.joints = joint_rad

    def set_gripper(self, open_fraction):
        self.calls.append(("gripper", open_fraction))
        if self.fail_gripper:
            raise RuntimeError("gripper error")
        self.gripper = open_fraction

    def close(self):
        self.calls.append(("close",))


class CombinedFakeBackend(FakeBackend):
    def set_targets(self, joint_rad, open_fraction, speed=10):
        self.calls.append(("set_targets", joint_rad, open_fraction, speed))
        self.joints, self.gripper = joint_rad, open_fraction


def goal_table(joints=(0.25, -0.25, 0.5, -0.5, 0.75, -0.75), opening=0.25):
    return dict(zip(GOAL_POSITION_KEYS.values(), (*joints, opening), strict=True))


class DeviceLayerTest(unittest.TestCase):
    def test_default_layer_reads_actual_state_and_never_commands(self):
        backend = FakeBackend()
        with RM65DeviceLayer(backend) as layer:
            self.assertEqual(backend.calls, [])
            initial = layer.begin_stepping()
            expected_keys = {
                *(f"follower/joint_position/joint{i}" for i in range(1, 7)),
                "follower/joint_position/gripper",
                "follower/command_timestamp",
            }
            self.assertEqual(set(initial), expected_keys)
            self.assertEqual(initial[COMMAND_TIMESTAMP_KEY], 0)
            self.assertEqual(initial[JOINT_POSITION_KEYS["gripper"]], 0.75)
            with self.assertRaises(PermissionError):
                layer.step(goal_table())
            self.assertEqual(layer.step({}), initial)
            layer.end_stepping()
            with self.assertRaises(RuntimeError):
                layer.step({})
            self.assertEqual(layer.begin_stepping(), initial)
        layer.close()
        self.assertEqual(backend.calls, [("read",), ("read",), ("read",), ("close",)])
        with self.assertRaises(RuntimeError):
            layer.begin_stepping()

    def test_complete_write_dispatches_canonical_order_and_reads_back(self):
        backend = FakeBackend()
        ordered = (0.25, -0.25, 0.5, -0.5, 0.75, -0.75)
        with RM65DeviceLayer(backend, allow_motion=True, joint_limits_rad=LIMITS, speed=5) as layer:
            layer.begin_stepping()
            commands = goal_table(ordered, 0.25)
            reversed_keys = dict(reversed(tuple(commands.items())))
            with patch("rm65_adapter.device_layer.time.time_ns", return_value=1234):
                measured = layer.step(reversed_keys)
            self.assertEqual(backend.calls[1:], [("move", ordered, 5), ("gripper", 0.25), ("read",)])
            self.assertEqual([measured[JOINT_POSITION_KEYS[joint]] for joint in ARM_JOINTS], list(ordered))
            self.assertEqual(measured[JOINT_POSITION_KEYS["gripper"]], 0.25)
            self.assertEqual(measured[COMMAND_TIMESTAMP_KEY], 1234)

    def test_optional_combined_backend_applies_both_targets_once(self):
        backend = CombinedFakeBackend()
        ordered = (0.25, -0.25, 0.5, -0.5, 0.75, -0.75)
        commands = goal_table(ordered, 0.25)
        with RM65DeviceLayer(backend) as read_only:
            read_only.begin_stepping()
            with self.assertRaises(PermissionError):
                read_only.step(commands)
        self.assertEqual(backend.calls, [("read",), ("close",)])

        backend = CombinedFakeBackend()
        with RM65DeviceLayer(backend, allow_motion=True, joint_limits_rad=LIMITS) as layer:
            layer.begin_stepping()
            measured = layer.step(commands)
            self.assertEqual(backend.calls, [("read",), ("set_targets", ordered, 0.25, 10), ("read",)])
            self.assertEqual(measured[JOINT_POSITION_KEYS["joint6"]], -0.75)
            self.assertEqual(measured[JOINT_POSITION_KEYS["gripper"]], 0.25)

    def test_rejects_bad_command_entirely_before_dispatch(self):
        backend = FakeBackend()
        with RM65DeviceLayer(backend, allow_motion=True, joint_limits_rad=LIMITS) as layer:
            layer.begin_stepping()
            first = GOAL_POSITION_KEYS["joint1"]
            cases = (
                {first: 0.0},
                goal_table() | {"wrist_camera/goal": 0.0},
                goal_table() | {first: 1.001},
                goal_table() | {first: float("nan")},
                goal_table() | {first: True},
                goal_table() | {first: "0.25"},
                goal_table() | {first: [0.25]},
                goal_table(opening=-0.01),
                goal_table(opening=1.01),
            )
            for table in cases:
                with self.subTest(table=table), self.assertRaises(ValueError):
                    layer.step(table)
            self.assertEqual(backend.calls, [("read",)])

    def test_partial_failure_is_visible_and_does_not_mark_command_complete(self):
        backend = FakeBackend()
        device = RM65FollowerDevice(backend, allow_motion=True, joint_limits_rad=LIMITS)
        backend.fail_arm = True
        with self.assertRaisesRegex(RuntimeError, "arm error"):
            device.set_commands(goal_table())
        self.assertEqual([entry[0] for entry in backend.calls], ["move"])
        backend.fail_arm, backend.fail_gripper = False, True
        with self.assertRaises(PartialCommandError) as raised:
            device.set_commands(goal_table())
        self.assertEqual(str(raised.exception.__cause__), "gripper error")
        measurements = device.get_measurements()
        self.assertEqual(measurements[COMMAND_TIMESTAMP_KEY], 0)
        self.assertEqual(measurements[JOINT_POSITION_KEYS["joint1"]], 0.25)
        self.assertEqual(measurements[JOINT_POSITION_KEYS["gripper"]], 0.75)
        device.close()

    def test_writes_require_valid_explicit_motion_configuration(self):
        backend = FakeBackend()
        with self.assertRaises(ValueError):
            RM65FollowerDevice(backend, allow_motion=True)
        with self.assertRaises(ValueError):
            RM65FollowerDevice(backend, allow_motion=True, joint_limits_rad=((1, -1),) * 6)
        with self.assertRaises(ValueError):
            RM65FollowerDevice(backend, speed=0)
        self.assertEqual(backend.calls, [])

    @unittest.skipUnless(importlib.util.find_spec("dm_env"), "upstream optional dm-env not installed")
    def test_dmenv_specs_match_produced_scalar_values(self):
        import numpy as np

        backend = FakeBackend()
        device = RM65FollowerDevice(backend, joint_limits_rad=LIMITS)
        specs = device.measurements_spec()
        commands = device.commands_spec()
        self.assertEqual(backend.calls, [])
        measured = device.get_measurements()
        self.assertEqual(set(specs), set(measured))
        self.assertEqual(set(commands), set(GOAL_POSITION_KEYS.values()))
        for name, spec in specs.items():
            self.assertEqual(spec.shape, ())
            spec.validate(measured[name])
        for name, spec in commands.items():
            spec.validate(np.float32(goal_table()[name]))
        device.close()


if __name__ == "__main__":
    unittest.main()
