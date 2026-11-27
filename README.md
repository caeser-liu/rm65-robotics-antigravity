# RealMan RM65 Robotics for Antigravity

Google Antigravity 的社区适配插件，面向标准六轴 **睿尔曼 RM65／RM65-B** 和 **因时 INSPIRE EG2-4C2** 二指夹爪。

- Antigravity skill 提供只读连通性检查、原生运动命令和 MuJoCo 检查的工作流。
- 实机后端使用 RealMan 官方 Python SDK，读取实测关节角和夹爪开口，支持关节路点、开度、力控抓取与松开。
- 仿真后端加载官方 RM65-B URDF，使用平行二指模型验证关节、夹爪指令和数据接口。夹爪几何与接触参数需要按实机校准。
- 独立 DeviceLayer 兼容桥用于自定义控制器。Google Robotics 的内置 `yam` 和 `so101` 启动器保留各自的设备配置。

## 安装

在 Antigravity CLI 中加载 skill。

```bash
agy plugin install https://github.com/caeser-liu/rm65-robotics-antigravity
```

也可从已克隆的仓库运行 `agy plugin install ./plugins/realman-rm65`。打包目录可通过 `agy plugin validate --strict plugins/realman-rm65` 核验。

在独立的 Python 3.11+ 环境中，按场景安装脚本后端。

```bash
git clone https://github.com/caeser-liu/rm65-robotics-antigravity.git
cd rm65-robotics-antigravity
python -m venv .venv
# Activate the environment using the command for your shell.
python -m pip install -e ".[simulation]"
# On a system supported by the vendor SDK, install the hardware extra as needed.
python -m pip install -e ".[hardware]"
```

## 仿真

下载标准 RM65-B 的 URDF 及相应网格，保留目录结构。运行一次本地关节和夹爪开度检查。[RealMan 官方模型](https://github.com/RealManRobot/rm_models/tree/cff49bb40f5ed0728505c03bff0e521a0dc21acd/RM65/urdf/RM65-B)

```bash
rm65-adapter sim-smoke --urdf /absolute/path/to/RM65-B.urdf
```

`sim-smoke` 输出同一仿真前后的实测关节角和开度。`SimRM65.advance(seconds)` 可显式推进仿真时钟。法兰夹爪模型采用几何近似，EG2-4C2 实机夹持力和控制时序应独立测量。

## 实机

根据示教器确认型号、控制器、工具安装以及原生夹爪在线状态。`ROBOT_HOST` 由操作者提供。首次检查只读取状态。

```bash
rm65-adapter status --host ROBOT_HOST
```

针对这台机器人的工作区与可达路点完成现场确认后，操作者可显式运行一次硬件命令。下面的命令请求 40% 开口。

```bash
rm65-adapter jaw --host ROBOT_HOST --opening 0.40 --execute
```

| 接口数据 | 单位 |
| --- | --- |
| `joint_rad` | 6 个弧度值，按设备关节顺序 |
| `gripper_open` | 0 表示闭合，1 表示张开 |
| 机械臂速度 | RealMan 控制器百分比 |
| SDK 夹爪速度和力控阈值 | RealMan 原生整数单位 |

该适配器使用控制器的原生夹爪协议。末端 Modbus 夹爪驱动需要单独适配。开始实验前需核对实际开度比例、工具坐标系及工作区。当前实机接口针对低速路点和夹爪指令。

## 接入自定义控制器

安装 `python -m pip install -e ".[simulation,playground]"` 后，可用 DeviceLayer 的 `follower` 键在仿真中保持六轴位置并调整夹爪。

```python
from rm65_adapter.device_layer import (
    GOAL_POSITION_KEYS,
    JOINT_POSITION_KEYS,
    RM65DeviceLayer,
)
from rm65_adapter.simulation import SimRM65

with SimRM65("/absolute/path/to/RM65-B.urdf") as arm:
    with RM65DeviceLayer(
        arm, allow_motion=True, joint_limits_rad=arm.joint_limits_rad
    ) as layer:
        state = layer.begin_stepping()
        goals = {
            GOAL_POSITION_KEYS[joint]: state[key]
            for joint, key in JOINT_POSITION_KEYS.items()
        }
        goals[GOAL_POSITION_KEYS["gripper"]] = 0.4
        for _ in range(60):
            state = layer.step(goals)
        print(state[JOINT_POSITION_KEYS["gripper"]])
```

这些后端在本地运行，无需配置 Gemini API 密钥。

## 验证范围

离线测试覆盖仿真接口、厂商 SDK 参数与返回值、DeviceLayer 键和命令校验。此版发布时未连接或驱动实机。实际控制器版本、末端配置和通信频率需要现场验证。

```bash
python -m unittest discover -s tests -v
```

接口依据来自 Google 和 RealMan 官方公开资料。

- [Antigravity 插件文档](https://antigravity.google/docs/plugins)
- [Google DeepMind Robotics 插件源码](https://github.com/google-deepmind/robotics-antigravity-plugin)
- [RM65 及夹爪模型](https://github.com/RealManRobot/rm_models)
- [RealMan API2](https://github.com/RealManRobot/RM_API2)
- [EG2-4C2 控制器协议](https://develop.realman-robotics.com/en/robot4th/json/endTool/)

本仓库适配代码使用 MIT 许可。厂商模型和 SDK 从各自来源获取。
