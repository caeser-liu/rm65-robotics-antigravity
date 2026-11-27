---
name: rm65-bringup
description: Bring up or simulate a RealMan RM65 or RM65-B six-axis robot with an INSPIRE EG2-4C2 two-finger gripper. Use for read-only status checks, local MuJoCo joint and jaw tests, or connecting a controller through DeviceLayer-style keys.
---

# RM65 and EG2-4C2

Use this skill for the standard six-axis RM65 or RM65-B with the RealMan controller's native EG2-4C2 gripper protocol. Ask for the controller address only when the user wants a hardware connection. Confirm the actual model, gripper connection mode, and installation-specific tool frame before planning motion.

## Simulation

Use an isolated Python environment with MuJoCo. Obtain the official RM65-B URDF and meshes from [RealMan's model repository](https://github.com/RealManRobot/rm_models). Keep the vendor directory structure alongside the URDF so its mesh paths resolve.

```bash
rm65-adapter sim-smoke --urdf /absolute/path/to/RM65-B.urdf
```

The simulator uses the official arm geometry and a parallel-jaw approximation for command and scene checks. Measure the physical tool frame and gripper stroke before using simulation results for placement on hardware.

## Hardware

Use the official [RealMan Python SDK](https://github.com/RealManRobot/RM_API2). Start with a read-only inspection. Joint angles are in radians in this adapter. The gripper opening is a fraction from 0 closed to 1 open. The controller reports native gripper units.

```bash
rm65-adapter status --host ROBOT_HOST
```

Hardware motion commands require the operator's explicit authorization and the `--execute` flag. Start from measured joints in a cleared work area and keep the controller's configured safety limits. Keep hardware calls on an operator-controlled, low-rate loop. The native gripper protocol and an end-tool Modbus driver are alternative configurations. Check which one the controller uses before opening a hardware session.

The adapter uses RealMan connection, joint, and jaw commands. The stock Google Robotics launcher has model-specific presets. Use this adapter in custom Python controllers through the documented key interface.
