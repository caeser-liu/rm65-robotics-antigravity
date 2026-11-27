"""Command-line entry point for simulation checks and operator-controlled RM65 commands."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Sequence


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    simulation = commands.add_parser("sim-smoke", help="Check one joint and jaw motion in MuJoCo")
    simulation.add_argument("--urdf", type=Path, required=True)

    for name, help_text in (
        ("status", "Read the connected arm and gripper"),
        ("move", "Send one arm joint waypoint"),
        ("jaw", "Set one jaw opening fraction"),
        ("grasp", "Send one force-limited grasp"),
        ("release", "Release the gripper"),
    ):
        command = commands.add_parser(name, help=help_text)
        command.add_argument("--host", required=True)
        command.add_argument("--port", type=int, default=8080)
        if name != "status":
            command.add_argument("--execute", action="store_true", help="Authorize this hardware motion")
        if name == "move":
            command.add_argument("--joint-rad", type=float, nargs=6, required=True)
            command.add_argument("--speed", type=int, default=10, help="Controller speed percentage")
        elif name == "jaw":
            command.add_argument("--opening", type=float, required=True)
        elif name in ("grasp", "release"):
            command.add_argument("--speed", type=int, default=100, help="Native gripper speed, 1–1000")
            if name == "grasp":
                command.add_argument("--force", type=int, required=True, help="Native threshold, 50–1000")
    return parser


def _sim_smoke(urdf: Path) -> dict:
    from .simulation import SimRM65

    with SimRM65(urdf) as arm:
        start = arm.read()
        goal = list(start["joint_rad"])
        lower, upper = arm.joint_limits_rad[0]
        goal[0] += 0.05 if upper - goal[0] >= 0.05 else -0.05
        if goal[0] < lower:
            raise RuntimeError("Joint 1 has insufficient travel for the simulation probe")
        arm.move_joints(goal)
        arm.set_gripper(0.25)
        arm.advance(1.0)
        final = arm.read()
        direction = goal[0] - start["joint_rad"][0]
        observed = final["joint_rad"][0] - start["joint_rad"][0]
        if direction * observed <= 0.0 or abs(observed) < 0.005:
            raise RuntimeError("The simulated arm did not respond to the waypoint")
        if abs(final["gripper_open"] - 0.25) > 0.10:
            raise RuntimeError("The simulated jaw did not reach the requested opening")
        return {"backend": "mujoco", "before": start, "after": final}


def main(argv: Sequence[str] | None = None) -> int:
    parser = _parser()
    args = parser.parse_args(argv)
    if args.command == "sim-smoke":
        print(json.dumps(_sim_smoke(args.urdf), indent=2, allow_nan=False))
        return 0
    motion = args.command != "status"
    if motion and not args.execute:
        parser.error("Hardware motion commands require --execute")
    from .hardware import HardwareRM65

    with HardwareRM65(args.host, args.port, enable_motion=motion) as arm:
        if args.command == "move":
            arm.move_joints(args.joint_rad, speed=args.speed)
        elif args.command == "jaw":
            arm.set_gripper(args.opening)
        elif args.command == "grasp":
            arm.grasp(speed=args.speed, force=args.force)
        elif args.command == "release":
            arm.release(speed=args.speed)
        print(json.dumps({"backend": "realman", "model": arm.model, **arm.read()}, indent=2, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
