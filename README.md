# Go2 + NERO Deployment

Go2 四足机器人与 NERO 七轴机械臂的独立部署项目。当前版本使用已有的 TorchScript 全身控制（WBC）策略，在 MuJoCo 中完成底盘和机械臂的联合仿真，并提供带安全状态机的键盘操作窗口。

> **当前范围**
>
> 本仓库目前只实现 `go2-nero sim`。Go2 DDS、NERO CAN 网关以及实机启动入口仍处于设计阶段，尚未接入或验证。

## 功能状态

| 项目 | 状态 | 说明 |
| --- | --- | --- |
| MuJoCo 联合仿真 | 可用 | 同步运行 Go2 12 个腿关节和 NERO 7 个臂关节 |
| TorchScript WBC 推理 | 可用 | 在 CPU 上运行，使用 219 维观测和 19 维动作 |
| 键盘遥操作 | 可用 | 包含起身、显式接管、正常停机、故障锁存和复位流程 |
| 速度遥测 | 可用 | 可显示最近 8 秒的期望速度与实测速度 |
| Go2 DDS / NERO CAN | 待实现 | 实机通信、设备桥和控制权回收尚未提供 |
| 实机测试 | 未验证 | 当前配置、阈值和停止时序不能直接作为实机安全依据 |

## 快速开始

### 环境要求

- 带图形桌面的 Linux 环境
- Python 3.11 或更高版本
- 64 位 Python 运行时
- 能够在本地打开 GLFW 窗口或 MuJoCo 原生窗口

项目依赖固定在 [pyproject.toml](pyproject.toml)，并同步列在 [requirements.txt](requirements.txt)。首次运行会加载约 55 MB 的模型资源和策略权重。

### 安装

克隆仓库并进入项目目录：

```bash
git clone <YOUR_REPOSITORY_URL> go2_nero_deploy
cd go2_nero_deploy
```

推荐使用虚拟环境进行可编辑安装：

```bash
python3.11 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -e .
```

也可以直接安装 `requirements.txt` 中的运行依赖，再以可编辑模式安装当前项目：

```bash
python -m pip install -r requirements.txt
python -m pip install -e . --no-deps
```

如果需要 CPU 版 PyTorch，可先安装 CPU wheel，再安装项目依赖：

```bash
python -m pip install torch==2.7.0 --index-url https://download.pytorch.org/whl/cpu
python -m pip install -e .
```

也可以使用 Conda：

```bash
conda create -n go2-nero python=3.11
conda activate go2-nero
python -m pip install -e .
```

当前模型、配置和权重从源码目录加载，请使用 `pip install -e .` 进行可编辑安装。

### 启动仿真

```bash
go2-nero sim
```

常用命令：

| 用途 | 命令 |
| --- | --- |
| 打开 MuJoCo 键盘控制窗口 | `go2-nero sim` |
| 显示期望速度与实测速度 | `go2-nero sim --telemetry` |
| 显式指定配置 | `go2-nero sim --config configs/sim.yaml` |
| 查看命令行帮助 | `go2-nero --help` |
| 查看仿真子命令帮助 | `go2-nero sim --help` |

## 键盘操作

启动后窗口默认处于 `Idle`。系统不会在启动或复位后自动输出动作，需要依次完成起身和显式接管。

| 按键 | 操作 |
| --- | --- |
| `Z` | 在 `Idle` 请求起身 |
| `C` | 在 `Ready` 且运动键和 Shift 均已释放时接管控制 |
| `Shift` + `W` / `S` | 前进 / 后退 |
| `Shift` + `A` / `D` | 左移 / 右移 |
| `Shift` + `Q` / `E` | 左转 / 右转 |
| `X` | 执行受控停机 |
| `Esc` | 立即撤销仿真输出并锁存故障 |
| `R` | 在 `Stopped` 或 `Fault` 状态复位到 `Idle` |

一次完整的仿真操作如下：

1. 启动后确认窗口显示 `Idle`，然后按 `Z`。
2. 等待趴姿准备、起身、腿姿对齐和机械臂归位完成，直到状态变为 `Ready`。
3. 释放方向键和 Shift，按 `C`。系统会进入 3 秒预热，检查站姿和关节误差后再进入 `WBC`。
4. 在 `WBC` 中按住 `Shift` 和对应方向键控制底盘。释放按键、窗口失焦或输入超时时，速度指令会逐步归零。
5. 按 `X` 执行受控停机。系统先减速，确认基座稳定，再收回机械臂并趴下。
6. 在 `Stopped` 或 `Fault` 状态，释放方向键和 Shift，确认机身稳定后按 `R` 返回 `Idle`。

仿真中的速度上限为前后 `0.25 m/s`、横移 `0.15 m/s`、转向 `0.35 rad/s`。键盘当前只控制底盘速度，末端执行器使用配置中的固定目标。

`Esc` 会在现代码中撤销 MuJoCo 输出并进入故障锁存，它是仿真界面的软件急停。接入实机时仍需要独立的硬件急停和设备侧停止链路。

### 窗口与显示

- Linux X11 下优先使用 MuJoCo 原生窗口，并显示左右状态侧栏。
- 其他桌面会话使用简洁的 GLFW 窗口。
- 鼠标左键拖动可旋转视角，滚轮可缩放。
- `Idle`、`Stopped` 和 `Fault` 状态下执行器输出为零，但仿真物理仍会继续运行。
- 原生窗口中的物理参数编辑只修改显示副本，不会写回控制后端。

## 配置

默认配置位于 [configs/sim.yaml](configs/sim.yaml)。通过 `--config` 指定其他 YAML 时，`model` 和 `policy` 的相对路径以该 YAML 所在目录为基准。

| 配置项 | 默认值或作用 |
| --- | --- |
| `model` | MuJoCo 场景 XML 路径 |
| `policy` | TorchScript WBC 权重路径 |
| `timestep` | 物理步长，默认 `0.005 s` |
| `decimation` | 每个控制周期的物理步数，默认 `4` |
| `default_angles` | 19 个关节的默认角度，单位为弧度 |
| `end_effector_target` | 末端目标，前两项为臂座局部坐标 XY，第三项为世界坐标高度 Z |
| `arm_kp` | NERO 七个臂关节的位置增益 |
| `arm_damping` | NERO 七个臂关节的阻尼 |
| `arm_force_limit` | 单个臂关节执行器的输出限幅 |

默认物理步长与控制抽取倍率对应 `50 Hz` 的 WBC 更新频率。末端目标默认是 `[-0.32, 0.0, 0.50]` 米，具体坐标转换见 [kinematics.py](src/go2_nero_deploy/kinematics.py)。

修改模型或权重时，需要保持以下约定：

- MJCF 中关节和执行器名称必须与 [interfaces.py](src/go2_nero_deploy/interfaces.py) 中的顺序一致。
- 策略输入仍需为 219 维，输出仍需为 19 维。
- 关节顺序按 `FR`、`FL`、`RR`、`RL` 排列四条腿，每条腿依次为 `hip`、`thigh`、`calf`，随后是 `joint1` 到 `joint7`。
- 关节目标使用 rad，关节速度使用 rad/s，四元数使用 `wxyz` 顺序。

## 项目结构

```text
.
├── assets/                     # MuJoCo 模型、网格和策略权重
│   ├── mujoco/go2_nero/
│   └── policy/go2_nero_wbc.pt
├── configs/
│   └── sim.yaml                # 默认仿真配置
├── src/go2_nero_deploy/
│   ├── backends/
│   │   └── mujoco_backend.py   # MuJoCo 反馈、步进和执行器写入
│   ├── cli.py                  # 命令行入口与控制循环
│   ├── interfaces.py           # 后端、状态和目标数据结构
│   ├── kinematics.py           # 末端目标到策略输入的坐标转换
│   ├── keyboard_viewer.py      # GLFW 窗口与键盘输入
│   ├── native_viewer.py        # Linux X11 原生窗口
│   ├── policy.py               # TorchScript 推理
│   ├── runtime.py              # 使能、输入超时、安全控制与输出撤销
│   ├── safety.py               # 反馈和目标合法性检查
│   ├── state_machine.py        # 起身、接管、停机和故障流程
│   └── telemetry.py            # 速度遥测
├── tests/
│   └── test_teleop.py          # 状态机、超时、急停与复位测试
├── LICENSE
└── pyproject.toml
```

控制数据沿以下路径流动：

```text
后端反馈 → Runtime → 状态机与策略 → Runtime → 后端输出
```

[RobotBackend](src/go2_nero_deploy/interfaces.py) 统一了读取反馈、使能、发送命令、停止和关闭接口。后续接入 Go2 DDS 或 NERO 设备时，可在 `src/go2_nero_deploy/backends/` 下实现同一接口，复用现有状态机、策略和安全检查。

## 测试

安装项目依赖后，在仓库根目录执行：

```bash
python -m unittest discover -s tests -v
```

当前测试无需打开图形窗口，覆盖以下路径：

- 起身、预热、WBC 接管和正常停机
- 输入断连、输入超时和重新进入死区
- 急停优先级以及故障状态下的复位限制
- 无输出状态继续推进仿真物理步
- 反馈时钟停止后的故障锁存

建议同时检查 Python 模块能否正常编译：

```bash
python -m compileall -q src tests
```

## 当前限制

- 只有 MuJoCo 后端，没有 Go2 DDS、NERO 串口/CAN 或设备桥实现。
- 没有实机只读探测和显式控制权交接入口。
- 键盘只控制底盘速度，末端目标固定在配置中。
- 原生 MuJoCo 侧栏只用于显示，侧栏中的模型编辑不会改变控制状态。
- 仓库内的仿真阈值、姿态容差和停机时序不能直接迁移到实机。
- 行走、末端跟踪精度和真实硬件行为均未完成验收。

## 资产与许可证

仓库根目录使用 [Apache License 2.0](LICENSE) 发布项目代码和文档。MuJoCo 场景、机器人网格和 TorchScript 权重包含从上游或现有工程迁移的资源，其来源与再分发条件需要结合原始项目确认。对外发布或商用这些资产前，应保留适用的上游许可证与署名信息。

当前策略权重位于 `assets/policy/go2_nero_wbc.pt`，SHA-256 为：

```text
08ea0288b36073bfa3e53fea35288c631e191455c1eabcf09a483cc886a003a4
```

替换模型、网格或权重时，请同步更新相应的来源、许可证和校验值记录。
