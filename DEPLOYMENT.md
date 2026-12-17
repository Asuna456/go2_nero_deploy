# Go2 策略控制与 NERO 遥控部署

当前仓库可运行 `go2-nero sim`，支持键盘在 `WALK` 和 `ARM` 模式间切换，操作 MuJoCo 联合仿真。Go2 DDS 实机后端、Go2 侧 NERO CAN 桥和实机启动命令仍待实现与联调。

## 控制架构

```text
Go2 的 IMU 和腿关节反馈 ─┐
                         ├→ 观测构建 → 策略推理 → 12 路腿目标 → Unitree SDK2 Python / DDS → Go2
速度请求 [vx, vy, wz] ───┘

遥控器 ──→ 输入映射 ──→ NERO 7 路关节位置目标 ──→ AgileX pyAgxArm / CAN ──→ NERO
             └········→ 可选的 Go2 速度请求 [vx, vy, wz]
```

- Go2 策略接收速度请求和传感器观测，只有前 12 路腿目标会进入 Go2 控制链。官方 Go2 示例用 `rt/lowstate` 接收反馈、用 `rt/lowcmd` 发送命令，并通过运动服务切换处理控制权。初次探测只订阅反馈。[Unitree Go2 低层示例](https://github.com/unitreerobotics/unitree_sdk2_python/blob/master/example/go2/low_level/go2_stand_example.py)
- NERO 遥控循环从实测关节角开始，按遥控器选中的关节和摇杆幅度更新目标，执行死区、速度、关节限位和姿态范围检查，再由 SDK 的普通关节运动接口 `move_j` 下发 7 个弧度值。NERO 驱动的命令入口只接收遥控产生的目标。夹爪在确认型号和 SDK 支持后单独配置。[AgileX NERO 接口](https://github.com/agilexrobotics/pyAgxArm/blob/master/pyAgxArm/protocols/can_protocol/drivers/nero/default/driver.py)
- 当前以太网控制主机运行 Go2 DDS、策略和键盘输入。由于 NERO CAN 位于 Go2 侧，`pyAgxArm` 和本地命令看门狗应运行在实际持有 CAN 的 Go2 Linux 节点，控制主机通过带序号和有效期的服务目标控制机械臂。[AgileX CAN 设置](https://github.com/agilexrobotics/pyAgxArm/blob/master/docs/can_user.md)

## 19 输出策略的控制分工

部署使用仓库已有的 **19 输出 WBC 策略**，不换模型、不改 219 维观测构造。每次推理仍生成并保留完整 19 路动作历史，只有前 12 路输出构成 Go2 腿目标，后 7 路不会进入 NERO 命令接口。

机械臂关节目标来自键盘遥控和起身/停机时的传统固定关节目标。实际臂角、臂速度和末端目标继续填入策略观测，保持原模型输入结构。现有 [推理实现](src/go2_nero_deploy/policy.py)、[状态机](src/go2_nero_deploy/state_machine.py) 和 [仿真配置](configs/sim.yaml) 定义了输入口径。

仿真首批验收包括固定臂站立、键盘单轴微调、低速行走，以及臂运动时腿策略继续使用完整网络历史。训练配置若对 19 路上一动作字段另有定义，部署观测需遵照该定义。

## 下载与安装

| 位置 | 准备项 | 用途及来源 |
| --- | --- | --- |
| 当前以太网控制主机 | 本项目、已有 `unitree_deploy` Conda 环境和策略权重 | 已确认环境为 Python 3.11.18，Torch 2.7.0 CPU、MuJoCo 3.17.0、GLFW、PyYAML 已安装。继续使用此环境，不另建环境。安装项目见 [README](README.md)。 |
| 与 Go2 通信的 Linux 主机 | `unitree_sdk2_python` | 官方 Python SDK。按官方 README 安装，其 Python Cyclone DDS 依赖为 `0.10.2`，缺少原生库时按官方 FAQ 编译并设置 `CYCLONEDDS_HOME`。[SDK 安装说明](https://github.com/unitreerobotics/unitree_sdk2_python#installation) |
| 持有 NERO CAN 的 Linux 节点 | `pyAgxArm`、`python-can`、系统包 `can-utils` | SDK 对接 SocketCAN，`can-utils` 用于诊断。按实际固件选择匹配的驱动和 CAN 启动流程。[SDK](https://github.com/agilexrobotics/pyAgxArm) · [固件参考](https://github.com/agilexrobotics/pyAgxArm/blob/master/docs/nero/firmware_reference.md) |
| 两条设备链路 | Go2 以太网线、NERO 电源和可访问的 CAN 接口、遥控器 | 若主机没有可用 CAN 口，准备支持 Linux SocketCAN 的 USB-CAN 适配器。确认 Go2 型号和固件允许低层控制，以及遥控接收链路能提供按钮、摇杆和掉线行为。[Go2 快速开始](https://support.unitree.com/home/zh/developer/Quick_start) · [NERO CAN 首次使用指南](https://github.com/agilexrobotics/pyAgxArm/blob/master/docs/nero/first_time_user_guide_can.md) |

SDK 源码仓库与项目保持同级，分别维护，不放进项目 Git 仓库。当前桌面已有 `/home/twil/Desktop/pyAgxArm`，`unitree_deploy` 环境中两家 Python 包均可导入。Unitree SDK 用于当前以太网控制主机。NERO CAN 在 Go2 侧，所以该侧仍需有可运行的 Linux 节点来安装 `pyAgxArm`、`python-can` 和 CAN 工具。桌面上的 pyAgxArm 源码可作参考，不代表控制主机能访问 Go2 侧 CAN。

```bash
# 仅当控制主机缺少 Unitree SDK 时，在桌面同级目录检出源码
git clone https://github.com/unitreerobotics/unitree_sdk2_python.git

# 在 Go2 侧持有 NERO CAN 的 Linux 节点上执行
cd ~
git clone https://github.com/agilexrobotics/pyAgxArm.git
python -m pip install python-can ./pyAgxArm
# Ubuntu / Debian
sudo apt install can-utils
```

控制主机继续用 `unitree_deploy` 运行策略和 Unitree Python SDK。Go2 侧需单独准备与其操作系统和 CPU 架构兼容的 Python 环境、`pyAgxArm`、`python-can` 和 `can-utils`。Unitree RL Lab、Isaac Lab 和 C++ SDK2 不是运行现有 TorchScript 权重所需的依赖。[Unitree RL Lab 安装及部署](https://github.com/unitreerobotics/unitree_rl_lab#deploy)

控制主机用 `ip -br addr` 找出 Go2 直连网卡并配置匹配网段地址。Go2 侧的 CAN 节点用 `ip -details link show` 检查接口，再按 NERO 固件和总线参数用 `candump` 观察反馈。[Go2 快速开始](https://support.unitree.com/home/zh/developer/Quick_start) · [AgileX CAN 设置](https://github.com/agilexrobotics/pyAgxArm/blob/master/docs/can_user.md)

## 目录规划

本机源码和 SDK 的目录建议保持为桌面下的同级目录。SDK 安装到 `unitree_deploy` 后，项目运行时通过已安装的 Python 包导入它们。Go2 侧 CAN 桥属于 Go2 设备的运行环境，不与本机项目目录混放。

```text
/home/twil/Desktop/
├── go2_nero_deploy/              # 项目 Git 仓库
├── pyAgxArm/                     # 已有 SDK 源码仓库，独立 Git 历史
└── unitree_sdk2_python/          # 可选的 Unitree SDK 源码检出

Go2 侧 Linux 节点/
├── pyAgxArm/                     # 在实际 CAN 节点安装
└── nero-bridge/                  # CAN 反馈、遥控目标和本地看门狗
```

```text
go2_nero_deploy/
├── assets/policy/                 # 仿真 WBC 和后续验证过的腿策略
├── configs/
│   ├── sim.yaml                   # 已有联合仿真配置
│   └── real.example.yaml          # 实机网卡、CAN、策略、输入与限制
├── src/go2_nero_deploy/
│   ├── cli.py                     # 仿真、只读探测和实机运行入口
│   ├── policy.py                  # 推理、观测历史、腿动作解码
│   ├── operator_input.py          # 遥控器输入与功能映射
│   ├── go2_control.py             # Go2 控制权、起身、推理与腿目标
│   ├── nero_teleop.py             # NERO 关节选择、缓动、超时处置
│   ├── safety.py                  # 反馈时效、命令约束和整机联锁
│   └── backends/
│       ├── mujoco_backend.py      # 已有联合仿真后端
│       ├── go2_dds.py             # SDK2 DDS 反馈、腿目标和控制权
│       └── nero_can.py            # pyAgxArm 反馈、7 路臂目标和停止
└── tests/                         # 回放、命令隔离、掉线和停机验证
```

实机配置分组记录 `go2`（网卡、DDS domain、关节映射）、`nero`（CAN 归属、接口、波特率、固件、零位和范围）、`policy`（权重和推理配置）及 `remote`（接收方式、按键、死区和超时）。若 CAN 在另一台机器，则在该机器加服务入口及本地看门狗。Go2 侧采用只含腿目标的命令类型，NERO 侧采用只含遥控目标的命令类型。整机停机联锁可以停止两侧，运动目标各自生成。

## 项目建好后怎么用

以下是**拟实现**的命令。现场参数填入 `configs/real.local.yaml`，该文件用于保存经联调确认的配置。

```bash
go2-nero real --config configs/real.local.yaml --probe
go2-nero real --config configs/real.local.yaml --mode arm --enable-motion
go2-nero real --config configs/real.local.yaml --mode legs --enable-motion
go2-nero real --config configs/real.local.yaml --mode combined --enable-motion
```

1. **安装和探测**。确认 Go2 直连网卡、NERO 电源和 CAN、遥控器输入。启动远端 NERO 服务（仅 CAN 位于另一台节点时），再运行 `--probe` 验证 Go2 的 IMU、12 个腿关节、遥控输入以及 NERO 的 7 轴反馈。需要显式使能才能看到反馈的固件，在后续臂单测阶段完成该项检查。只读入口保持无运动输出。[NERO 固件反馈流程](https://github.com/agilexrobotics/pyAgxArm/blob/master/docs/nero/first_time_user_guide_can.md)
2. **机械臂单测**。在底盘稳定、活动范围清空时运行 `--mode arm`。确认键盘输入回中后显式使能，用 `1`–`7` 选择一个关节，按住 `Shift` 并短按 `W/S` 产生小幅目标变化。松开 `Shift` 即停止改变目标，切换关节前先回中。停臂方式按负载和固件实测，健康状态可保持位置。
3. **机器狗单测**。把 NERO 固定在经过验证的停放姿态，运行 `--mode legs`。人工请求起身并在站稳后接管。Go2 低层链路取得控制权后才允许输出，避免和原厂运动服务同时下发。先测试零速度和稳定站立，再由速度请求控制低速行走。若输入没有提供速度请求，默认目标为零。腿单测模式在使用联合权重时仍需要其合同要求的臂观测。
4. **整机操作**。通过前两项后运行 `--mode combined`。键盘用 `Tab` 切换 **臂控 / 行走** 模式，切换前松开 `Shift` 和方向键。臂控模式把 Go2 速度请求归零，Go2 策略继续维持站立，按键只改变选中臂关节目标。行走模式保持机械臂目标，键盘方向键提供 `vx / vy / wz`，由策略生成腿动作。首轮验收先做站立时键盘控臂和固定臂时 Go2 低速行走。
5. **停止**。正常停止时先取消键盘运动请求，再按实测顺序停稳底盘、保持或停放机械臂、释放设备控制权。窗口失焦、设备反馈超时或推理失败时，触发已验证的设备停机动作并保持故障，恢复后重新人工使能。若本机失去 Go2 侧 NERO 服务连接，由本地看门狗执行停臂流程。实机使用前验证现场急停和断联处置。

当前仿真的键盘操作已实现如下。按 `Tab` 仅在 WBC 接管后切换模式。切换后先松开移动键和 Shift，再按住 Shift 开始新的输入。窗口失焦会清空按键状态，Go2 速度请求回到零。

| 模式 | 按键 | 动作 |
| --- | --- | --- |
| `WALK` | `Shift` + `W/S` | 前进 / 后退 |
| `WALK` | `Shift` + `A/D` | 左移 / 右移 |
| `WALK` | `Shift` + `Q/E` | 左转 / 右转 |
| `ARM` | `1`–`7` | 选择 NERO 的 J1–J7 |
| `ARM` | `Shift` + `W/S` | 增加 / 减少选中关节角度 |
| 两种模式 | `Tab` | 切换模式，切换时 Go2 速度请求清零 |

运行仿真用 `conda activate unitree_deploy` 后执行 `python -m pip install -e .`，再运行 `go2-nero sim`。项目当前的实机入口和 Go2 侧 CAN 服务仍待实现。

验收时记录两种命令来源，验证策略输出无法写入 NERO 后端。按「仿真验证 → 只读探测 → 有限单设备动作 → 整机运行」推进，覆盖遥控掉线、以太网或 CAN 断开、推理异常、正常停机及人工复位。
