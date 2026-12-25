# 项目结构与功能说明

本文面向刚接手项目的开发者，说明仓库当前包含的代码、各模块的职责边界和已提供的功能。内容以当前源码、配置和测试为准。仓库中的实机部署设计请阅读根目录的 [DEPLOYMENT.md](../DEPLOYMENT.md)，仿真操作与安装说明请阅读 [README.md](../README.md)。

## 项目当前状态

项目提供 Go2 与 NERO 的 MuJoCo 联合仿真，使用已有 TorchScript WBC 策略控制仿真中的机器人，并通过键盘操作行走速度和机械臂关节。另有 Go2 DDS 只读状态探测，以及实机配置文件的字段检查。

当前没有实机运动控制后端，也没有 Go2 侧 NERO CAN 服务。`probe-go2` 只读取 `rt/lowstate`，`check-real-config` 只检查配置内容。它们都不会驱动真实机器人。实机通信和运动行为尚未在硬件上验证。

## 顶层目录

```text
.
├── assets/
│   ├── mujoco/go2_nero/       # MuJoCo 场景、机器人模型和网格资源
│   └── policy/                # TorchScript WBC 权重
├── configs/
│   ├── sim.yaml               # 默认仿真模型、策略和控制参数
│   └── real.example.yaml      # 待现场信息填充的实机配置模板
├── docs/                      # 项目结构与功能说明
├── src/go2_nero_deploy/       # Python 程序包
├── tests/                     # 遥操作、状态机与故障路径测试
├── DEPLOYMENT.md              # 实机部署设计与现场信息清单
├── README.md                  # 安装、仿真操作与使用说明
├── pyproject.toml             # 包元数据、依赖和命令行入口
└── requirements.txt           # Python 依赖清单
```

## Python 模块职责

### 程序入口与运行编排

| 模块 | 职责 |
| --- | --- |
| `cli.py` | 定义 `go2-nero` 命令。`sim` 加载配置并组装仿真，`probe-go2` 启动只读探测，`check-real-config` 检查实机配置。仿真循环在此处接收输入、推进后端、更新状态并刷新窗口。 |
| `runtime.py` | 协调操作输入、反馈读取、状态机、命令生成和后端输出。处理输入中断、反馈过期、速度限幅与渐变、模式切换、停止、复位和故障锁存。 |
| `interfaces.py` | 定义统一的 `RobotState`、`JointTarget` 和 `RobotBackend` 协议，以及 19 个关节的标准顺序。仿真后端和未来后端需要按此数据合同提供反馈和接收目标。 |

控制循环的数据流为：

```text
键盘输入 → Runtime → 安全检查与状态机 → WBC / 固定关节目标 → RobotBackend
                                      ↑                         │
                                      └────── RobotState 反馈 ──┘
```

### 控制逻辑

| 模块 | 职责 |
| --- | --- |
| `state_machine.py` | 管理只读待机、起身、准备、WBC 接管、制动、受控停机和故障等阶段。生成阶段目标、WBC 目标及机械臂键盘目标，并检查转换条件。 |
| `policy.py` | 加载 TorchScript WBC 权重，维护策略历史，按 219 维观测运行推理并返回 19 维动作。 |
| `safety.py` | 检查反馈时间戳、维度和数值有效性，评估基座姿态与趴姿，并验证关节目标和增益。 |
| `kinematics.py` | 处理机械臂安装座、基座和末端目标间的位姿坐标变换，为策略观测构造末端位姿信息。 |
| `operator_input.py` | 定义操作事件、轴输入、死区键状态及带时间戳的输入数据协议。 |
| `telemetry.py` | 汇总并显示最近一段时间的期望与实测基座速度。由 `sim --telemetry` 启用。 |

模块边界上，状态机负责阶段和目标选择，Runtime 负责调度及输入/反馈时效处理，安全模块负责输入数据和目标检查，后端负责反馈与设备交互。策略推理不负责键盘解析、状态转换或设备通信。

### 后端与操作窗口

| 模块 | 职责 |
| --- | --- |
| `backends/mujoco_backend.py` | 加载 MuJoCo 模型，提供关节与基座反馈，写入执行器目标，推进仿真并在停止或关闭时撤销输出和释放资源。 |
| `backends/go2_probe.py` | 订阅 Unitree DDS 的 `rt/lowstate`，提取电机角度、速度、IMU 和可用的电池信息。该类不创建命令发布器。 |
| `keyboard_viewer.py` | 提供 GLFW 仿真窗口、键盘映射、鼠标视角控制、状态显示和可选速度遥测显示。 |
| `native_viewer.py` | 在支持的 Linux X11 桌面会话中提供 MuJoCo 原生窗口及 X11 键盘输入。 |

`RobotBackend` 协议目前由 `MujocoBackend` 实现。`Go2ReadOnlyProbe` 是只读诊断工具，不实现该控制协议，也不是 Go2 运动后端。仓库中尚无 NERO CAN 后端。

### 资源、配置与验证

| 路径 | 用途 |
| --- | --- |
| `assets/mujoco/go2_nero/` | Go2 与 NERO 联合模型、MuJoCo 场景 XML 及网格文件。 |
| `assets/policy/go2_nero_wbc.pt` | 已有 TorchScript WBC 策略权重。 |
| `configs/sim.yaml` | 仿真模型和策略路径、物理步长、控制抽取倍率、默认关节角及末端目标和臂部参数。相对路径以该配置文件所在目录为基准。 |
| `configs/real.example.yaml` | 实机信息模板。需填写并确认硬件字段；当前入口只检查配置，不启用运动。 |
| `tests/test_teleop.py` | 覆盖遥操作状态转换、接管与停机、输入超时、机械臂键盘目标、急停、复位和反馈时钟故障等路径。 |
| `pyproject.toml` | 声明 Python 版本、运行依赖、包发现方式和 `go2-nero` 命令行入口。 |

## 当前功能

| 功能 | 状态 | 当前行为 |
| --- | --- | --- |
| MuJoCo 联合仿真 | 已实现 | 仿真 Go2 的 12 个腿关节和 NERO 的 7 个臂关节，可打开交互窗口。 |
| WBC 策略推理 | 已实现 | TorchScript 模型使用 219 维观测并输出 19 维动作，默认配置每 4 个 5 ms 仿真步运行一次。 |
| 键盘行走控制 | 已实现 | WBC 接管后按住 Shift 配合 W/S、A/D、Q/E 输入前后、横移和转向速度。速度有上限和渐变约束。 |
| 键盘机械臂控制 | 已实现 | 切换到 ARM 模式后选择 J1–J7 并微调所选关节。目标受 MuJoCo 模型关节范围限制。 |
| 状态与安全流程 | 已实现 | 启动时保持只读，需要显式起身和接管。支持受控停机、软件急停故障锁存和满足条件后的人工复位。 |
| 速度遥测 | 已实现 | 可选显示近期的期望速度和仿真实测速度。 |
| Go2 DDS 只读探测 | 已实现 | 接收 `rt/lowstate`，打印电机状态和 IMU 数据，不发送运动命令。运行环境需提供 Unitree Python SDK。 |
| 实机配置检查 | 已实现 | 校验硬件字段、Go2 关节索引、NERO 关节范围、策略输入输出维度和运动使能必须关闭等条件。 |
| Go2 实机运动控制 | 未实现 | 当前没有实机反馈/命令后端，也没有可用的实机运行入口。 |
| NERO 实机通信与运动控制 | 未实现 | 当前没有 Go2 侧 CAN 服务或本项目的 NERO 控制后端。 |
| 实机安全行为验证 | 未验证 | 仿真中的阈值、流程和停止行为不能视作已在实体硬件上验证。 |

## 运行入口

安装后可通过以下命令查看各入口：

```bash
go2-nero sim
go2-nero sim --config configs/sim.yaml --telemetry
go2-nero probe-go2 --iface <网卡名> --domain 0
go2-nero check-real-config --config configs/real.example.yaml
go2-nero --help
```

`sim` 是当前完整的机器人控制流程入口。`probe-go2` 需要实际可用的 Unitree SDK、网络接口和 DDS 配置。示例实机配置中含待替换值，未完成现场信息填写时配置检查会报告缺失项。

## 接口约定

- 标准关节顺序为 FR、FL、RR、RL 四条腿，每条腿依次 hip、thigh、calf，随后是 NERO 的 `joint1` 至 `joint7`。
- 角度以弧度表示，关节速度以弧度每秒表示，姿态四元数使用 `wxyz` 顺序。
- 当前策略合同为 219 维输入和 19 维输出。仿真保留完整策略输出，具体执行逻辑由状态机及 MuJoCo 后端决定。
- `RobotBackend` 负责提供 `read`、`enable`、`send`、`halt` 和 `close` 生命周期操作。反馈或输出操作异常会由 Runtime 进入故障处理。
- 配置中的 `model` 和 `policy` 相对路径按 YAML 文件位置解析。

修改模型、关节映射或策略时，应同时检查这些合同在 `interfaces.py`、`policy.py`、`mujoco_backend.py` 和配置中的对应关系。
