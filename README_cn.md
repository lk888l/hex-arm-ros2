# Firefly Y6 ROS 2 驱动

[English](README.md) | **中文**

六轴 Firefly Y6 的 ROS 2 Jazzy 驱动、MoveIt 2 规划和 Gazebo 仿真工作区。
当前真机通过 **Meow 固件 / SocketCAN** 在 can2 上连接 Firefly Y6 和 GR80。
软件零点校准仅处理 **J2～J5**，保留 J1/J6 的方向与零偏。

| 要做什么 | 入口 | 命令执行位置 |
|---|---|---|
| 打开 MoveIt，规划并模拟执行 | [MoveIt 模拟](#moveit-quick-start) | 容器 |
| 用 MoveIt 控制当前机械臂 | [MoveIt 真机](#real-hardware) | 宿主机 |
| 手扶拖动，使用重力补偿和阻尼 | [手扶拖动](#hand-guiding) | 容器 |
| 查看模型、普通 mock 或 Gazebo | [其他模拟模式](#simulation-modes) | 容器 |
| 接入双臂、外设或其他机器人的 ROS 工程 | [工程集成指南](docs/integration_cn.md) | 容器 |

导航：[环境与构建](#environment) · [MoveIt 真机](#real-hardware) ·
[开发与测试](#development) · [常见问题](#troubleshooting) · [文档索引](#documentation)

GUI 和 Gazebo 依赖可按需选择：`hex_arm_visualization` 提供 RViz 与关节滑块界面的依赖，
`hex_arm_simulation` 提供 Gazebo 依赖，原有 launch 入口继续可用。
无界面真机部署只需选择所需驱动/MoveIt 包，并设置 `use_rviz:=false`。
集成指南还提供 `scripts/test.sh portability`，验证复制到外部工作区后的独立构建。

<a id="environment"></a>

## 环境与构建

本地 Ubuntu 24.04 使用图形桌面的终端；WSL2 使用 Ubuntu/WSL 终端。
`docker-dev.sh` 在**宿主机**执行，`build.sh` 和 `ros2` 在**容器**执行：

| 环境 | 工作区 | 识别方式 |
|---|---|---|
| 宿主机 | `/home/kk/kk_data/ros2_project/hex-arm-ros2` | 本机用户的终端 |
| 容器 | `/workspaces/hex_arm_ros2` | `root@hex-arm-dev`，容器名 `ros2-jazzy-arm` |

宿主机仓库路径不同时替换下方 `cd` 路径；容器挂载路径仍为 `/workspaces/hex_arm_ros2`。
全新克隆后先安装 vcstool，在宿主机仓库根目录执行 `vcs import . < hex_arm.repos`，将独立 Rust 驱动检出到控制器同级目录 `src/hex-arm`。本地联调也可将此目录链接到已有检出。使用 Docker 时可用 `HEX_ARM_SDK_PATH` 指定该检出的绝对路径。

驱动提交仅存在于本机时，在全新的 ROS 工作区使用以下命令。

```bash
git clone --no-hardlinks /home/kk/kk_data/rust_project/hex-arm src/hex-arm
git -C src/hex-arm checkout --detach "$(python3 -c 'import yaml; print(yaml.safe_load(open("hex_arm.repos"))["repositories"]["src/hex-arm"]["version"])')"
```

首次使用或 Dockerfile 改动后，先在宿主机仓库目录执行 `./scripts/docker-dev.sh build`。
随后启动容器并进入：

```bash
cd /home/kk/kk_data/ros2_project/hex-arm-ros2
./scripts/docker-dev.sh up
./scripts/docker-dev.sh shell
```

首次使用或源码更新后，在容器内构建工作区：

```bash
cd /workspaces/hex_arm_ros2
./scripts/build.sh
source install/setup.bash
```

已有构建时跳过 `build.sh`；每个新容器终端仍需 `source install/setup.bash`。
真机控制运行期间，先完成正常停机，再修改配置、构建或切换控制程序。

<a id="docker-setup"></a>
<a id="nvidia-独立显卡加速"></a>

### Docker 与图形环境

脚本自动选择本地 Ubuntu 的 X11 配置或 WSL2 的 WSLg 配置。
NVIDIA 主机需要 Container Toolkit，`HEX_ARM_GPU=auto` 自动选择 GPU；`none` 禁用 NVIDIA。
无图形桌面时使用 `HEX_ARM_HEADLESS=1`。环境诊断在宿主机运行 `./scripts/docker-dev.sh doctor`。

原生 Compose、NVIDIA 安装和 WSL2 配置见 [Docker 开发环境](docs/docker_development_cn.md)；
窗口、授权与 OpenGL 问题见 [图形界面诊断](docs/gui_and_cli_simulation_cn.md)。

<a id="moveit-quick-start"></a>

## MoveIt 模拟

按上节准备容器与构建后，在容器执行：

```bash
cd /workspaces/hex_arm_ros2
source install/setup.bash
ros2 launch hex_arm_moveit_config moveit_mock.launch.py
```

该入口包含模拟硬件、轨迹控制器、`move_group` 和带 MotionPlanning 面板的 RViz，
使用 `mock_components/GenericSystem`，不连接机械臂。默认姿态为
`startup_ready = [0,-1.350,1.430,-0.300,0,0]` rad。

在 RViz 选择规划组 `arm` 和当前起始状态，使用 **Interact** 拖动末端。
先点 **Plan** 检查预览，再点 **Plan & Execute** 模拟执行。
停止时在 launch 终端按 Ctrl+C，等待子进程退出。

| 可选参数 | 用途 |
|---|---|
| `use_rviz:=false` | 无界面规划与模拟执行 |
| `limits_profile:=commissioning` | 体验保守低速限制；默认 `sim`，另可选 `verified` |

`limits_profile` 只改变模拟规划限位。物理效果需要 Gazebo；
详细操作、碰撞模型和限速配置见 [MoveIt 仿真指南](docs/moveit_simulation_cn.md)。

<a id="real-hardware"></a>

## MoveIt 真机

### Firefly Y6 + GR80，使用 hachimeow-gui 安装参数

在宿主机图形终端运行。先在 GUI 中释放总线。六个臂电机使用节点 1–6，空载 GR80 使用节点 15，按产品约定直接安装在 `link_6` 上。

```bash
HEX_ARM_CAN_IFACE=can2 ./scripts/docker-dev.sh up
HEX_ARM_CAN_IFACE=can2 ./scripts/docker-dev.sh real-launch moveit gui-gr80 --inspect
```

`--inspect` 仅读取身份、失能状态、编码器和当前驱动限矩。首次可用下面的命令启动真机观察和规划。

```bash
HEX_ARM_CAN_IFACE=can2 ./scripts/docker-dev.sh real-launch moveit gui-gr80
```

这个入口采用 GUI 的 Firefly v2 默认安装参数，方向为 `[-1,-1,1,1,1,1]`，六轴零偏为零。GUI 中修改的安装参数保存在会话里。若改过零偏、方向、力矩系数、增益或限矩，在释放 GUI 前从其开发者控制台取出本次设置，将返回的 JSON 作为宿主机环境变量 `HEX_ARM_GUI_SETTINGS` 传给上述命令和执行命令。

```js
const s = await window.__TAURI_INTERNALS__.invoke("raw_arm_session");
JSON.stringify({installation: s.installation, gains: s.gains, limits: s.limits, gravity_scale: s.gravity_scale})
```

在实物上验收这套安装的零偏、方向、共享 MIT 量程和力矩预算后，用 `--inspect` 输出的 `installation_sha256` 标识该配置。驱动会核对身份、实际驱动限矩、力矩标定和独立 PD 预算。GUI 限矩留空时沿用设备的 `0x4572`，填写的限矩必须已在设备上生效。若 `joints_without_shared_mit_headroom` 列出关节，其驱动限矩已占满预算，当前配置仅支持观察和规划。

```bash
HEX_ARM_CAN_IFACE=can2 HEX_ARM_GUI_QUALIFIED_SHA256='已验收配置的64位哈希' \
  ./scripts/docker-dev.sh real-launch moveit gui-gr80 enable_execution:=true
```

启动时六轴按实测位置预装重力保持，关节边界反馈容差为 0.003 rad。最终连续 3 秒满足位置误差 ≤ 0.005 rad、速度 ≤ 0.02 rad/s 后开放执行，无自动展开轨迹。GR80 保持被动，载荷取自产品 URDF，MoveIt 以夹爪 TCP 为末端，并使用覆盖整个开合行程的碰撞包络。本次生成的配置随启动日志保存。

### 使用已有硬件配置的裸臂

真机通过 `hex-arm` 的外部参考接口跟随 MoveIt 的定时轨迹。Meow 电机现在使用六轴共享压缩 MIT。
下文的 can2 数据来自原逐轴 MIT 部署。切换前需要对本机配置的压缩量程、驱动总限矩和独立 PD 预算重新验收，
并在该配置的 `bus` 下记录 `shared_mit_qualified`。新通信模式的实机验收由各安装现场完成。
ROS 2 单独使用和 MoveIt 接入方式见[工程集成指南](docs/integration_cn.md#使用-hex-arm-执行轨迹)。

下面的命令对应先前验收的 can2 裸臂。使用本机配置
`config/hardware/firefly_y6.meow.can2.moveit_deployment.local.yaml`，
其中保存电机身份、方向、零偏与运动范围。
`*.local.yaml` 不提交 Git；新检出仓库或换臂后，先按实物建立配置并核对标定，
见 [软件零点校准](docs/zero_calibration_cn.md)。

### 1. 检查入口姿态

先停止 GUI MIT、重力补偿及其他控制入口，同一时间仅保留一个真机控制程序和一个运动客户端。
每次断电重启后，先按下表摆放到折叠入口，再执行自动启动；单位均为 rad：

| 姿态 | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---:|---:|---:|---:|---:|---:|
| 折叠入口 `folded_position_rad` | 0 | **−1.570** | **1.570** | 0 | 0 | 0 |
| 启动完成及关机返回位 `startup_ready` | 0 | −1.350 | 1.430 | −0.300 | 0 | 0 |

启动在使能前核对六轴绝对编码器反馈，渐入重力补偿并验证实测位置保持。
随后 Meow 按 **J2 → J4 → J3** 执行：J2 到 −1.350、J4 到 −0.300、J3 到 1.430。
ROS 轨迹按本次 MoveIt 速度、加速度上限及行程计算时长，最终通过 ready 静止验收后开放执行和 RViz。
权威配置见 [startup.yaml](src/hex_arm_controller/config/startup.yaml)。

J1/J5 允许 **0.03 rad** 摆放偏差，J2/J3/J4 允许 **0.01 rad（约 0.57°）**。
J6 必须处于硬件位置范围内，并在展开前按需平滑回零。
部署 profile 的 `measured_position_margin_rad: 0.01` 使 J2 可在 −1.580～−1.560 rad、
J3 可在 1.560～1.580 rad 进入启动。保持目标及首次轨迹起点将边界微差约束到合法命令范围，
实际反馈仍用于重力与故障检查。显式 `align_folded:=true` 可允许基座和腕部在有界范围内先对齐。

### 2. 启动 MoveIt（宿主机完整命令）

**如果当前提示符是 `root@hex-arm-dev`，先执行 `exit` 返回宿主机。**
然后从宿主机图形终端执行：

```bash
cd /home/kk/kk_data/ros2_project/hex-arm-ros2
HEX_ARM_CAN_IFACE=can2 ./scripts/docker-dev.sh up
HEX_ARM_CAN_IFACE=can2 ./scripts/docker-dev.sh real-launch moveit \
  /workspaces/hex_arm_ros2/config/hardware/firefly_y6.meow.can2.moveit_deployment.local.yaml \
  enable_execution:=true \
  position_limits:=hardware \
  dynamics_limits:=custom \
  planning_limits_file:=/workspaces/hex_arm_ros2/src/hex_arm_moveit_config/config/joint_limits_deployment.yaml \
  align_folded:=true \
  allow_enable_transient:=true
```

此命令会使能并自动移动机械臂；保持终端运行。
profile 和规划 YAML 参数使用**容器内绝对路径**。
监督入口核对 CAN 适配器序列号与物理通道，并负责信号转发、审计日志和最终失能校验。

| 参数 | 作用 |
|---|---|
| `enable_execution:=true` | 使能真机，启动验收通过后允许轨迹执行 |
| `position_limits:=hardware` | 取 URDF 与硬件 profile 的位置范围交集 |
| `dynamics_limits:=custom` + `planning_limits_file:=...` | 取正式规划 YAML 与硬件的动态限值交集；速度还受 URDF 限制 |
| `align_folded:=true` | 显式允许基座和腕部先进行有界对齐，再展开 |
| `allow_enable_transient:=true` | 允许使能和重力渐入时的短暂速度余量，随后仍需静止验收 |

无界面规划服务可追加 `use_rviz:=false`。无图形桌面的宿主机还需在 `up` 与
`real-launch` 两条命令前同时设置 `HEX_ARM_HEADLESS=1`，入口会自动关闭 RViz。
只观察和规划而不使能时，将 `enable_execution`、`align_folded` 和
`allow_enable_transient` **同时改为 `false`**。

### 3. 等待验收，再规划执行

启动动作结束后还有 **3 秒 ready 静止验收**。
期间 MoveIt 执行动作接口尚未开放，RViz 等待验收通过后自动打开。
看到 `MoveIt startup verified: execution available` 后，在 RViz 选择 `arm`，
以当前状态为起点执行 **Plan** / **Plan & Execute**。无界面客户端也必须等待这条日志。
`startup_ready:=false` 不能绕过协议启动验收。

灰影规划预览默认按每个轨迹点 `0.05 s` 循环播放。在当前 RViz 窗口设置
**Displays → MotionPlanning → Planned Path → State Display Time = 0.05 s**，
保持 **Loop Animation** 勾选；若播放暂停，可取消后再次勾选以解除暂停。
修改 **Velocity Scaling** 或 **Accel Scaling** 后需重新 **Plan**。
灰影显示规划预览，固定播放时序不与真机速度同步；
查看实际反馈姿态请使用由 `/hex_arm/internal/state` 硬件反馈更新的 **Scene Robot**。

下表为旧版 can2 真机部署记录。

| 项目 | 数值或行为 |
|---|---|
| 位置范围 | J1 ±2.86；J2 [−1.57,2.09]；J3/J4 ±1.57；J5 ±1.54；J6 ±2.79 rad |
| 硬件速度 / 加速度 | 2.234021 rad/s / 1.256637 rad/s² |
| MoveIt 规划速度 / 加速度 | 2.010619 rad/s（115.2°/s）/ **0.9375 rad/s²** |
| Kp / Kd | Kp `[100,100,150,110,80,80]` N·m/rad；Kd 六轴 15 N·m·s/rad |
| 重力补偿 | 六轴比例 1.0；J2 前馈限幅 ±5 N·m |
| 扭矩预算 | 总上限与 PD 配置上限均为 1000‰；额外预留 0，`pd_allocation: remaining` |

共享 MIT 帧发送位置、速度、增益和前馈。新部署须在 `bus.shared_mit_drive_limit_permille`
填写六轴各自审核的驱动器上限。控制器计入报文量化误差，逐轴核对前馈和独立 PD 预算，
支持 `fixed` 和 `remaining` 两种策略。
重力前馈连续按实测六轴姿态计算，涵盖 J2 的 0～1.57 rad 范围。

注意以下限速与单位关系：

- GUI 的 Rev/s、Rev/s² 分别乘 `2π`，才是 ROS / MoveIt / Rust 的 rad/s、rad/s²。
- 真机位置默认取硬件与 URDF 的交集，动态默认 `commissioning`；提高硬件速度仍保留 0.1 rad/s、0.1 rad/s² 动态上限，除非显式选择动态配置。
- RViz 速度和加速度缩放是额外比例，均设为 1.0 才能使用完整规划限值。
- Meow 开机展开、准备对齐及关机收拢沿用本次 MoveIt 的速度、加速度上限，按行程自动计算轨迹时长；关机返回 ready 默认使用 0.25/0.25 速度、加速度缩放。最终 ready 静止验收为 3 秒。
- 旧 `replacement.local.yaml` 保留窄窗口；日常部署使用上方命令的 `moveit_deployment.local.yaml`。

2026-09-30 已通过三个大范围 MoveIt 组合目标、返回 ready、受控回折及确认失能，
当时总扭矩上限为 650‰。当前 100% 与动态 PD 分配已通过离线校验，尚未重新做真机动作复测；
完整 URDF 边界及附加载荷未穷举验收。
RViz 速度缩放 1.0 现在对应原先 0.9 的速度上限（115.2°/s），规划加速度保持 0.9375 rad/s²；这组组合尚未重新进行真机动作复测。
配置细节与实测见 [替换臂部署说明](docs/meow_replacement_deployment_cn.md)和
[验收记录](docs/commissioning_evidence/2026-09-30-can2-moveit-deployment.md)。

### 4. 正常停止

在拥有 `real-launch` 的终端第一次按 **Ctrl+C**，工作位置的机械臂先经 MoveIt 返回 ready，
再按 **J3 → J4 → J2** 受控回折并确认失能。
若已经处于折叠终点，确认静止后直接失能。
对显式原地保持或旧版原地启动的兼容报告，若仍在其摆放窗口、且只有已知折叠模型接触，
先预检全部路径，再按同一顺序回折并保持 J1/J5/J6 实测角度。
额外接触或路径检查失败时请求失能并报告失败。
关机返回 ready 默认使用 **0.25/0.25** 速度、加速度缩放。
默认退出入口通过实例 StopArm 服务确认旧目标结束，保留静止后的控制器指令参考，
等到最终禁能确认后再结束 ROS；清理阶段复用本次有效回执。
`soft-stop.json` 分别报告 `motion_completed` 和 `disabled_confirmed`，
其中 `motion_report` 指向含完整计划、FJT 反馈、控制器状态和 Rust 插补时长的详细报告。
再次 Ctrl+C 或故障走立即停机路径。
返回 ready 和回折的关机轨迹逐条使用 **0.11 rad 路径跟踪容差**；最终到位仍需满足 0.015 rad
位置误差及 0.02 rad/s 静止检查。返回轨迹经 MoveIt 严格规划和逐点检查后交给 FJT 控制器执行。

等待回折结果与 `VERIFIED structured disabled_confirmed` 后再断电。
保留本次 `startup-ready.json`、`launch.log`、`driver-shutdown.json` 路径；
后续停止工具需要本次启动报告。额外 ROS 终端须使用同一容器和相同 `ROS_DOMAIN_ID`。
更换 CAN 接口见 [接口绑定说明](docs/meow_mit_deployment_cn.md#更换-can-接口)。

<a id="hand-guiding"></a>

## 手扶拖动：重力补偿与阻尼

本模式使用 `Kp=0`、重力前馈与速度阻尼，不执行展开或轨迹跟踪。
先停止其他控制程序，在已构建的容器工作区执行：

```bash
cd /workspaces/hex_arm_ros2
source install/setup.bash
ros2 launch hex_arm_bringup gravity_comp.launch.py \
  hardware_profile:=/workspaces/hex_arm_ros2/config/hardware/firefly_y6.meow.can2.hand_guiding_full_range.local.yaml \
  activate_hardware:=true \
  damping:='[2.0, 2.0, 2.0, 2.0, 2.0, 2.0]'
```

使能及重力渐入期间扶稳机械臂，等待 `hand_guiding_ready` 后拖动。
阻尼使运动减速，但不会锁定位置；本模式没有 MoveIt 碰撞检查。
停止前先扶稳，在另一个已加载环境的容器终端执行：

```bash
ros2 service call /hex_arm_gravity_comp/stop std_srvs/srv/Trigger '{}'
```

Ctrl+C 也会停止，但不会自动回位或折叠。
阻尼调节、反馈余量、速度保护和失能回执见 [手扶拖动操作说明](docs/hand_guiding_cn.md)。

<a id="simulation-modes"></a>

## 其他模拟模式

以下命令均在已构建并加载环境的**容器终端**执行，一次选择一种模式：

| 模式 | 功能 |
|---|---|
| `view` | RViz + 关节滑块，仅预览模型 |
| `mock` | ros2_control 模拟硬件，支持轨迹 action |
| `gz` | Gazebo Harmonic 物理仿真 |

```bash
# URDF 与关节滑块
ros2 launch hex_arm_bringup view.launch.py

# 普通 mock
ros2 launch hex_arm_bringup mock.launch.py use_rviz:=true

# Gazebo
ros2 launch hex_arm_bringup gz.launch.py headless:=false use_rviz:=true
```

这些入口没有 MotionPlanning 面板。`view` 使用独立命名空间；滑块单位为 rad，
Centre 将 J3 设为模型 v2 的 0。使用完毕后在启动终端按 Ctrl+C。

<a id="simulation-cli"></a>

### 命令行发送模拟轨迹

先启动 `mock` 或 `gz`，在另一个已加载环境的容器终端发送：

```bash
ros2 action send_goal /firefly_arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "trajectory: {joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6], points: [{positions: [0.15, 0.25, -0.32, -0.2, 0.15, -0.1], time_from_start: {sec: 2, nanosec: 0}}]}"
```

成功时返回 `SUCCEEDED`、`error_code: 0`。目标必须包含六轴，角度以 rad 填写，
多点轨迹的 `time_from_start` 必须递增。该接口不经过 MoveIt 碰撞检查，
mock/gz 也不会自动拦截超限命令。Ctrl+C 仅退出发送目标的 CLI 客户端。
完整字段说明和 Python 示例见 [命令行模拟指南](docs/gui_and_cli_simulation_cn.md)。

<a id="development"></a>

## 开发与测试

### 控制接口与架构

MoveIt 通过 `/firefly_arm_controller/follow_joint_trajectory` 的标准
`control_msgs/action/FollowJointTrajectory` 接口执行轨迹：

```text
MoveIt
  -> ros2_control / firefly_arm_controller (100 Hz)
  -> hex_arm_hardware (C++, 非实时模块直连 Zenoh / Protobuf)
  -> hex_arm_controller (Rust, 500 Hz)
  -> SocketCAN / CAN-FD / Meow MIT 电机
```

MoveIt 检查碰撞，轨迹控制器检查跟踪误差，Rust 负责总线、插值、坐标换算、
重力补偿及底层保护。历史模块职责见
[运行架构与迁移](docs/architecture_refactor_cn.md)。

控制链路只使用 C++ Zenoh 直连，旧 Python bridge 已移除。
构建依赖、实时邮箱及故障恢复说明见
[C++ Zenoh 直连后端](docs/zenoh_direct_transport_cn.md)。

### 测试级别

根据改动选择测试，在已构建并加载环境的容器中执行：

| 命令 | 范围 |
|---|---|
| `./scripts/test.sh unit` | 无硬件单元测试 |
| `./scripts/test.sh protocol` | C++ 直连插件、Zenoh 与 Rust mock 故障场景 |
| `./scripts/test.sh action-can` | 通过 ros2_control 和 Rust 驱动库执行 FollowJointTrajectory，在内存 CAN 上验证换向和取消 |
| `./scripts/test.sh mock` | 轨迹 action 与控制器生命周期 |
| `./scripts/test.sh gz` | 无界面 Gazebo 轨迹 |
| `python3 src/hex_arm_moveit_config/test/test_moveit_mock.py` | 无界面 MoveIt 规划、碰撞检查和模拟执行 |

### 可复现性

`hex_arm.repos` 固定上游修订，检入的描述包保留原始网格和来源记录。
首次构建前运行 `vcs import . < hex_arm.repos`，控制器使用同级目录 `src/hex-arm` 中的驱动源码。
保留 `install/` 及其在 `build/` 中的链接目标。
如需对照历史描述、协议及电机源码，在独立目录导入[审计清单](docs/upstream-audit.repos)。

<a id="troubleshooting"></a>

## 常见问题

| 现象 | 处理方法 |
|---|---|
| `docker is not installed or is not on PATH`，提示符为 `root@hex-arm-dev` | 执行 `exit` 返回宿主机，再运行 `docker-dev.sh`；若已在宿主机则检查 Docker 和 PATH |
| `ros2: command not found` 或找不到包 | 进入 `ros2-jazzy-arm`，加载 `install/setup.bash`；缺少构建时先运行 `build.sh` |
| source 报路径缺失 | 核对容器及挂载；不要在宿主机或旧容器复用本容器生成的 symlink-install |
| 窗口不出现、显示授权错误 | 在宿主机图形终端运行 `docker-dev.sh doctor`；按图形诊断文档处理 |
| 只有模型/滑块，没有 MotionPlanning | `view` 仅预览；规划使用 MoveIt mock 或上方真机入口 |
| 真机启动时 RViz 尚未打开 | 等待启动和 3 秒静止验收；失败时查看本次 `startup-ready.json` 的 `passed/error` |
| `another supervised real launch already owns can2` | 在原启动终端完成正常停止 |
| `independent PD cap cannot be guaranteed` | 按关节复核共享 MIT 驱动器上限、标定后的前馈和独立 PD 预算 |
| 停机尾部出现 `context is invalid` 或 `process has died` | 查看完整日志、启动报告及 `driver-shutdown.json` 的 `disabled_confirmed`，不能仅凭尾部 ROS 错误判断 |
| J2 滑块与电机 Rev 正负相反 | 本臂方向为 −1，`q = −2π × motor_rev + zero_offset_rad`；滑块显示 ROS 角度 |
| J3 与旧记录相差约 1.57 rad | 模型 v2 使用 `q_v2 = q_v1 − 1.57`；profile 须为 schema v3、`joint_coordinate_version: 2` |
| Plan 失败或目标碰撞、超限 | 从当前状态选择可达且无碰撞的目标；`commissioning_start` 只是规划参考 |

同一个 `ROS_DOMAIN_ID` 下避免同时启动多套机械臂 launch。
启动门控与退出日志细节见 [启动门控记录](docs/commissioning_evidence/2026-09-30-moveit-startup-gate.md)。

<a id="documentation"></a>

## 文档索引

| 文档 | 用途 |
|---|---|
| [替换臂 Meow 部署](docs/meow_replacement_deployment_cn.md) | 逐轴 MIT 帧下的历史 can2 配置与实机试验 |
| [Meow MIT 与 CAN 绑定](docs/meow_mit_deployment_cn.md) | 历史非压缩 MIT 协议、单位与 profile |
| [手扶拖动操作说明](docs/hand_guiding_cn.md) | 重力补偿、阻尼、反馈保护与停止 |
| [软件零点校准](docs/zero_calibration_cn.md) | 换臂或重新标定 |
| [MoveIt 仿真](docs/moveit_simulation_cn.md) | 规划窗口、碰撞模型与限位配置 |
| [图形界面与命令行模拟](docs/gui_and_cli_simulation_cn.md) | GUI 排查、action 与 Python 示例 |
| [Docker 开发环境](docs/docker_development_cn.md) | Compose、NVIDIA 安装与 WSL2 |
| [运行架构与迁移](docs/architecture_refactor_cn.md) | 模块职责、构建与独立部署 |
| [运行架构、测量与发布验证](docs/runtime_optimization_cn.md) | 状态竞争修复、通信采集及 MoveIt 升级契约 |
| [C++ Zenoh 直连后端](docs/zenoh_direct_transport_cn.md) | 后端切换、实时快照、命令新鲜度与完整插件基准 |
| [当前实机状态与后续优化](docs/commissioning_cn.md) | 历史调试过程与后续计划 |
| [验收记录索引](docs/commissioning_evidence/README.md) | 各轮试验结果与原始证据 |

共享 MIT 部署应按本次 SDK 提交、固件和标定配置记录实机验收结果。
