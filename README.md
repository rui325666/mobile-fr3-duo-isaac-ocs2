# Mobile FR3 Duo · Isaac Sim + OCS2 + LeRobot

在 Isaac Sim 中用 OCS2 同时控制移动底盘、升降柱和双臂，录制带三路 RGB、双腕六维力与四路可选触觉图的 LeRobot v3.0 数据。项目采用 Franka 官方 **Mobile FR3 Duo with Vision and Manipulation Kit**，提供自动运动和接触测试，首次运行可以直接生成可回读的数据集。

**[English quickstart](docs/quickstart.en.md) · [厨房取盘](experiments/kitchen/) · [安装](#安装) · [自动验收](#自动验收) · [手动控制与录制](#手动控制与录制) · [ROS 依赖](docs/ros.md) · [数据字段](docs/recording.md) · [触觉原理](docs/tactile.md)**

```mermaid
flowchart LR
  T["双 TCP 目标"] --> C["默认 OCS2 Arm MPC"]
  W["双 TCP 和可选躯干目标"] --> F["可选 OCS2 WBC"]
  F -->|"底盘速度 + 15 个关节位置"| B
  C -->|"18 维位置参考"| B["ROS 2 / Isaac 桥"]
  G["左右夹爪角度"] --> B
  B --> S["Isaac Sim 5.1 · PhysX"]
  S -->|"关节、底盘反馈"| C
  S -->|"关节、底盘 TF"| F
  S -->|"图像、力、状态"| R["时间戳同步"]
  B -->|"下一步驱动目标"| R
  R --> D["LeRobot v3.0"]
```

默认使用 FaSim 的 `ocs2_arm_controller/Ocs2ArmController`。可选的 `ocs2_wbc_controller/Ocs2WbcController` 还支持同时指定躯干和两个 TCP 的世界系目标。优化变量为底盘 x、y、yaw，升降柱和左右各七个关节。两只 Robotiq 2F-85 使用独立指令。项目不包含动力学力矩 WBC、自动避障或实机接口，仅用于仿真。

## 轮式全身控制 WBC

[![Mobile FR3 Duo 全身控制演示，点击查看 MP4](docs/wbc-preview.jpg)](https://raw.githubusercontent.com/rui325666/mobile-fr3-duo-isaac-ocs2/main/docs/wbc-demo.mp4)

[观看四段 Isaac Sim 实录](https://raw.githubusercontent.com/rui325666/mobile-fr3-duo-isaac-ocs2/main/docs/wbc-demo.mp4) · [运行步骤与验收标准](docs/wbc.md) · [本次实测数据](docs/wbc-result.json)

需要 Five Ages 的 `ocs2_wbc_controller` 时，给下面的安装命令加 `--wbc`。新机安装 Isaac Sim 并克隆仓库后，执行 `./install.sh --apt --jazzy-snapshot --wbc`。**已完成原版安装**的用户更新仓库后，只需执行 `./scripts/install_wbc.sh`，需要 Jazzy 的 xacro。

```bash
./run verify --wbc           # 录制 180 帧并回读 LeRobot
./run verify --wbc --contact  # 单独检查夹爪、接触力和四路触觉
./run wbc-demo               # 自动运行四段运动、验收并导出带数据面板的 MP4
```

以上命令逐个运行。手动操作时给 `start` 和 `target` 都加 `--wbc`，`record` 的命令保持不变。WBC 来自上游公开发布的标准二进制包，安装脚本会校验 SHA-256 并解压到 `.deps/wbc`。两个私有源码子模块不随仓库发布。

## 厨房取盘实验

[![Mobile FR3 Duo 从洗碗机上篮取盘，点击查看四倍速预览](experiments/kitchen/videos/preview.jpg)](https://raw.githubusercontent.com/rui325666/mobile-fr3-duo-isaac-ocs2/main/experiments/kitchen/videos/kitchen-4x.mp4)

[41 秒预览](https://raw.githubusercontent.com/rui325666/mobile-fr3-duo-isaac-ocs2/main/experiments/kitchen/videos/kitchen-4x.mp4) · [原速录像与实测数据面板](https://raw.githubusercontent.com/rui325666/mobile-fr3-duo-isaac-ocs2/main/experiments/kitchen/videos/kitchen.mp4) · [下载安装、运行命令与三轮验收结果](experiments/kitchen/)

机器人从关门状态开始，开门拉篮、右手取盘、左手托门归篮，再转向灶台，待盘子接触台面后松爪。启用 WBC 并按上方实验说明准备厨房资产后，执行 `./run kitchen`。三轮完整测试中两轮通过，另一次未完成关门归篮且持盘距离超限。仅用于仿真，控制器使用物体位姿和接触反馈。

## 安装

目标环境为 **Ubuntu 24.04 x86_64、Isaac Sim 5.1.0 独立版、ROS 2 Jazzy、Pinocchio 3.x**。需要 NVIDIA RTX GPU、可用驱动、联网下载依赖和本地编译环境。建议在路径不含空格的目录下操作。无需配置 GitHub SSH 密钥、Hugging Face 账号或下载原作者的 ROS 工作区与数据集。

### 1. 安装 Isaac Sim 5.1.0

先检查 [NVIDIA 硬件与驱动要求](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/requirements.html)，从 [NVIDIA 下载页](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/download.html) 下载 Linux x86_64 独立版，按[工作站安装说明](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_workstation.html)解压、完成首次启动并退出。以下示例采用项目默认路径，已有相同版本可跳过解压。

```bash
export FR3_ISAAC="$HOME/isaac-sim-standalone-5.1.0"
mkdir -p "$FR3_ISAAC"
unzip "$HOME/Downloads/isaac-sim-standalone-5.1.0-linux-x86_64.zip" -d "$FR3_ISAAC"
(cd "$FR3_ISAAC" && ./post_install.sh)
"$FR3_ISAAC/isaac-sim.sh"
```

如安装到其他位置，每个终端都要先执行 `export FR3_ISAAC=/实际的安装目录`，该目录应直接包含 `python.sh` 与 `VERSION`。本项目固定 5.1 方便复现。NVIDIA 已停止支持此版本，其他版本尚未验证。资产包文件名中的 `isaacsim6` 指厂商发布目标，实际启动使用本仓库的 5.1 适配层。

### 2. 克隆与安装

在新终端执行。首次安装前先确认 `nvidia-smi` 能识别显卡。Ubuntu 最小系统若缺少 Git 或 unzip，可先用 apt 安装 `git unzip`。

```bash
git clone https://github.com/rui325666/mobile-fr3-duo-isaac-ocs2.git
cd mobile-fr3-duo-isaac-ocs2
```

**干净的 Ubuntu 24.04，没有安装 ROS 2**，使用以下命令。它通过 sudo 安装系统依赖，使用临时配置的 ROS Jazzy 签名快照选取兼容的 Pinocchio 3.x。执行前可查看[软件源和版本说明](docs/ros.md)。请用普通用户运行脚本。

```bash
./install.sh --apt --jazzy-snapshot
```

**已经装好兼容的 Jazzy、Pinocchio 3.x 和系统依赖**，改用以下命令，无需 sudo。已有 Pinocchio 4.x 的机器请先看 [ROS 安装说明](docs/ros.md)，安装器不会自动降级它。

```bash
./install.sh
```

只需选上面一条安装命令。两种方式默认都编译公开的 OCS2、FaSim 包，下载并校验官方 USD，生成与检查 URDF，建立独立的 LeRobot 环境，安装 TacEx 并运行离线自检。安装需要一定时间，完成时会显示 `Offline checks passed.`。中断后可重跑原命令。默认生成物均保存在当前目录，Isaac Sim 和系统 ROS 依赖除外。

| 可选参数 | 用途 |
| --- | --- |
| `--wbc` | 额外安装隔离的 WBC 和 Pinocchio 4.1，保留默认控制器 |
| `--no-tactile` | 省略 TacEx，保留三路 RGB 及力反馈。验收用 `./run verify --no-tactile` |
| `--control-only` | 省略录制和触觉。运行 `./run start --headless --no-rgb` 后在另一个终端执行 `./run target --demo` |
| `FR3_BUILD_JOBS=1` | 加在安装命令之前，降低编译内存峰值 |
| `FR3_ROS_WS` / `FR3_LEROBOT` / `TACEX_ROOT` | 可选的已有环境绝对路径。复用时需在启动各终端中保持一致，详见各组件文档 |

## 自动验收

先关闭其他同域仿真。在仓库根目录逐条执行，无需手动启动 ROS 节点或录制器。

```bash
./run doctor
./run verify
./run verify --contact
```

| 命令 | 检查内容 |
| --- | --- |
| `doctor` | 离线检查 33 组姿态下 70 个坐标系、控制器加载路径、轮组运动学和 LeRobot 写入回读 |
| `verify` | 启动无界面 Isaac 和 OCS2，双手沿世界系前移 5 cm、上抬 4 cm。验证 MPC 观测、底盘和升降柱运动，以及左右 TCP 在 3 秒测量末的误差均小于 15 mm |
| `verify --contact` | 双臂保持，夹爪闭合到两个固定的 44 mm 测试块，验证四指均从空载进入接触并产生触觉图变化。该用例不测自由物体搬运 |

两个在线测试都会自动关闭进程。每次输出独立的 `dataset/verification/<类型_时间>/`，包含 180 帧的 `v1/` 数据集、`tracking.json`、`audit.txt` 和运行日志。以终端打印的 `Passed` 及实际输出目录为准。默认 30 Hz 指**仿真时间**，渲染 6 秒数据可能需要更长的实际时间。

## 手动控制与录制

每个终端先进入仓库根目录。如果只装了 RGB 版本，移除下面两处 `--tactile`。

**终端一** 启动仿真，等待 `FR3 ready in OCS2`。移除 `--headless` 可请求本地图形窗口。Ctrl+C 会停止控制器和仿真。

```bash
./run start --headless --tactile
```

**终端二** 启动录制器，输入 `2` 并回车，等到首帧到达。动作结束后输入 `3` 保存，再输入 `q` 退出。输入 `1` 丢弃当前未保存片段，`4` 回看上一段。默认写入 `dataset/v1`，再次启动会另建版本目录。

```bash
./run record --tactile --task "Move both hands forward and up while closing both grippers partway."
```

**终端三** 发送一次双臂运动目标，查看终端跟踪报告。演示动作结束后回到终端二保存。

```bash
./run target --demo --seconds 3
```

也可以在终端三单独控制 TCP 或夹爪。位移相对于当前 TCP，沿 `fr3_world` 坐标轴，单位为米，重复命令会累积位移。夹爪为绝对角度，0 表示张开，上限 0.8 rad。

```bash
./run target --left 0.02 0 0 --right 0.02 0 0 --grip 0.3 0.3
./run target --grip 0 0
./run target --hold
./run target --enable
```

保存后用实际版本目录执行 `./run audit dataset/v1`。如需外部程序控制，`/dual_target/stamped` 接收 `nav_msgs/Path`，依次为左右 TCP 世界系目标，`/grippers/commands` 接收左右两个角度组成的 `std_msgs/Float64MultiArray`。使用 `./run ros2 topic list` 查看同域话题。

## 数据与适用范围

- [录制约定及字段索引](docs/recording.md)涵盖 53 维状态、20 维动作、三路 256 × 256 RGB 视频和可选的四路 160 × 120 触觉图。RGB 选用头部 ZED 左目和两个腕部 D405。不会自动录制整套厂商传感器的所有通道。
- 当前观测与**下一物理步**的驱动目标配对，按仿真时间戳同步。TCP 位姿相对地面 `base_link`，四元数为 xyzw。腕部反力包含重力与惯性项。指尖力统计各刚性指尖对所有物体的净接触力。
- 官方夹爪没有 GelSight 凝胶垫。[四路虚拟触觉](docs/tactile.md)通过指尖深度、PhysX 接触力和 TaximTorch 光学模型估计，未做实物标定。
- 仿真只在 USD 会话层适配嵌套刚体、惯量与驱动参数，原始文件不变。精简规划模型不含碰撞几何，关闭机器人自碰撞，保留与场景物体的接触。底盘指令通过两个动力轮组执行。
- ROS 2 默认仅本机发现，使用域 86。更改域时请在各终端设置相同的 `FR3_DOMAIN`。请勿连接实机。

## 目录与排错

| 位置 | 内容 |
| --- | --- |
| [config/task.info](config/task.info) · [config/wbc.info](config/wbc.info) | MPC 代价、关节限制和求解参数 |
| [model/generate_urdf.py](model/generate_urdf.py) | 根据厂商 USD 在本地生成规划 URDF 并校验正运动学 |
| [sim.py](sim.py) · [control.py](control.py) · [swerve.py](swerve.py) | PhysX 仿真、ROS 2 控制器和底盘转向 |
| [record.py](record.py) · [fr3_schema.py](fr3_schema.py) · [audit.py](audit.py) | 录制、数据定义与离线校验 |
| `assets/` · `.deps/` · `.run/` · `dataset/` | 本地生成的资产、依赖、构建及日志、数据集。Git 默认忽略 |

- **下载中断** 可重跑安装。若 GitHub 发布页不可达，下载器自动尝试官方 API。也可将[原始压缩包](https://github.com/frankarobotics/franka_simulation/releases/download/v0.1.0/mobile_fr3_duo_with_vision_and_manipulation_kit-isaacsim6.tar.gz)放入 `assets/` 并保留原文件名。安装器将验证整包和内部清单。
- **启动超时** 先确认已在桌面完成 Isaac Sim 首次启动和着色器缓存，检查 `.run/sim.log`、`.run/controller.log` 和 `.run/activate.log`。重新打开未加载其他 ROS 工作区的终端，运行 `./run doctor`。
- **录制等不到同步帧** 核对两个终端的触觉开关和 ROS 域，确认未使用 `--no-rgb`。可用 `./run record --tactile --timeout 90` 延长等待。缺帧不会用旧图或零值补齐。
- **换目录或系统更新** CMake 和虚拟环境可能包含绝对路径。建议在新目录重新克隆安装，先单独保存自己的 `dataset/`。

## 第三方来源

[Franka 官方 v0.1.0](https://github.com/frankarobotics/franka_simulation/releases/tag/v0.1.0) 提供机器人资产。[FaSim arms_ros2_control](https://github.com/fiveages-sim/arms_ros2_control/tree/6d06a354c5e32ba8647c8017e2a9c481b82c7ef4) 与 [OCS2 ROS 2](https://github.com/legubiao/ocs2_ros2/tree/b6268687e908a781ce73a5514cb37eabc297097e) 提供控制栈。[LeRobot](https://github.com/huggingface/lerobot/tree/55e752f0c2e7fab0d989c5ff999fbe3b6d8872ab) 和 [TacEx](https://github.com/DH-Ng/TacEx/tree/f2051944e469a961241271fbf6fb60e272fc336b) 分别用于录制和触觉仿真。安装脚本从上游下载所需版本，第三方组件和资产各自遵循原有条款。本仓库是独立集成项目。
