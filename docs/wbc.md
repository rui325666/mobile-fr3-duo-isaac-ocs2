# Mobile FR3 Duo 轮式全身控制

[返回安装步骤](../README.md#安装) · [下载 18.5 秒实录](https://raw.githubusercontent.com/rui325666/mobile-fr3-duo-isaac-ocs2/main/docs/wbc-demo.mp4) · [读取本次运动报告](wbc-result.json)

[![Isaac Sim 中的 Mobile FR3 Duo 向左伸展，右栏为同步关节反馈](wbc-preview.jpg)](https://raw.githubusercontent.com/rui325666/mobile-fr3-duo-isaac-ocs2/main/docs/wbc-demo.mp4)

## 本次录像的实测结果

仿真共收到 706 次时间递增的 MPC 观测和 724 条底盘速度命令。位移以第一段开始前的状态为零点。误差是各段结束时目标与反馈之间的三维距离，单位均为毫米。

| 动作 | 底盘位移 | 升降变化 | 左 TCP 误差 | 右 TCP 误差 | 躯干误差 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 抬升、双臂展开 | 105 | +100 | 8.41 | 5.83 | 7.71 |
| 向左伸展 | 223 | +150 | 3.50 | 4.05 | 4.86 |
| 向右换位 | 136 | +70 | 3.75 | 5.80 | 3.74 |
| 回位、张开夹爪 | 7 | 0 | 8.92 | 8.97 | 9.61 |

每段要求三个目标的位置误差均小于 30 mm、姿态误差小于 0.1 rad、两只夹爪角误差小于 0.03 rad。另检查底盘和升降柱位移、两臂实际运动、MPC 更新与控制模式。表中为这一次录像的数值，其他机器上的结果可能有差异。

## 选择安装命令

先在 Ubuntu 24.04 amd64 上按 [README](../README.md#安装) 安装 Isaac Sim 5.1.0 独立版并克隆项目。打开未加载其他 ROS 工作区的终端，进入项目根目录。以下三种情况选一条即可。

| 当前环境 | 命令 |
| --- | --- |
| 新装 Ubuntu，还没有 ROS | `./install.sh --apt --jazzy-snapshot --wbc` |
| 已有兼容的 ROS 2 Jazzy、Pinocchio 3.x 和[系统依赖](ros.md) | `./install.sh --wbc` |
| 已完成原版安装并更新到这个版本 | `./scripts/install_wbc.sh` |

需要系统的 `ros-jazzy-xacro`。若只做控制，可以在前两条命令后加 `--control-only`，此时没有 LeRobot 和视频面板所需的 Python 环境。选择 `--no-tactile` 可以省略 TacEx，并保留 RGB 和演示录像。

**来源与隔离。** 默认的 Arm 控制器仍用[公开源码构建](ros.md)。额外的 WBC 使用 [Five Ages 官方说明](https://github.com/fiveages-sim/docs/blob/main/source/4-reference/controllers/3-ocs2_wbc.md)指定的[标准包](https://github.com/fiveages-sim/arms_ros2_control/releases/tag/v1.6.0)。其中包含 `ocs2_wbc_controller`、`ocs2_wheel_humanoid`、`ocs2_wheel_humanoid_ros` 与 `lina_planning`。运行无需克隆私有的 `ocs2-wbc-controller`、`ocs2-humanoid` 源码库。若要修改这两个上游模块内部的 C++ 实现，需要向上游获取源码权限。

[安装器](../scripts/install_wbc.sh)固定 Five Ages 1.6.0、[OCS2 1.4.0](https://github.com/legubiao/ocs2_ros2/releases/tag/v1.4.0) 和 Jazzy 2026-09-11 快照中的兼容包。下载约 160 MiB，解压约 793 MiB。逐个比对 SHA-256 后用 `dpkg-deb -x` 解包。缓存位于 `.deps/fasim-cache`，独立运行环境位于 `.deps/wbc`。只有 WBC 进程加载该目录中的 Pinocchio 4.1.0、ros2_control 4.48.0 与匹配的 Fast DDS。系统 ROS 和原来的 LeRobot 环境保留各自版本。请勿把该目录加入全局 shell 配置。

## 验收和录像

不用提前启动仿真。以下命令从仓库根目录逐个执行。

```bash
./scripts/install_wbc.sh --check
./run control --wbc --check
./run verify --wbc
./run verify --wbc --contact
./run wbc-demo
```

- 前两条离线检查动态链接、消息序列化、软件包路径和模型。在线测试使用本机 ROS 域 86。先关闭同域其他仿真和控制器。
- `verify --wbc` 在双臂跟踪、躯干自由模式下录制并回读 180 帧 LeRobot v3 数据。检查 FSM、底盘解锁、双臂状态、MPC 更新、底盘和升降柱位移，以及两个 TCP 在第 3 秒的位置误差小于 15 mm。无 TacEx 时使用 `./run verify --wbc --no-tactile`，跳过接触用例。
- `verify --wbc --contact` 保持 HOLD，在两个固定测试块上闭合夹爪，检查四路接触力和光学触觉变化。该用例只测接触链路。两项验收结果分别写入 `dataset/verification/wbc_motion_*/` 和 `wbc_contact_*/`。
- `wbc-demo` 启动独立外部相机和 WBC，按[四段世界系目标](../sequence.py)控制机器人。只有通过运动检查才会渲染右侧数据面板。需要含 libx264 的 FFmpeg、DejaVu 或 Lato 字体和录制环境。如果 FFmpeg 不在 PATH，先执行 `export FR3_FFMPEG=/实际路径/ffmpeg`。可用 `./run wbc-demo --output-dir .run/my-demo` 指定一个尚不存在的目录。

输出包括原始外部视角 `raw.mp4`、逐帧仿真状态 `raw.jsonl`、目标和反馈报告 `sequence.json`、成片 `wbc-demo.mp4`。按仿真时间每秒 30 帧播放。数据面板显示相对起点的底盘平面位移、升降柱绝对位置、左右各七轴的关节角变化和夹爪角。成片用仿真相机与关节实测值生成，未使用机载 RGB 数据流。录制 LeRobot 时请另用 `verify` 或 `record`。

## 手动指定两个 TCP 和躯干

终端一启动仿真，等待 `FR3 ready in OCS2 WBC`。需要图形窗口时去掉 `--headless`。若要记录触觉，增加 `--tactile`。

```bash
./run start --wbc --headless
```

终端二发送目标。前三组位移依次为左手、右手、躯干相对当前位姿沿世界系 x、y、z 的位移，单位为米。姿态保持不变。夹爪角度为绝对值，单位为弧度。重复命令会累加位移。

```bash
./run target --wbc --left 0.12 0.06 0.12 --right 0.12 -0.06 0.12 \
    --body 0.10 0 0.08 --grip 0.4 0.4 --seconds 5
./run target --wbc --hold
```

`--seconds` 指从发出目标到测量的仿真时间。要恢复 MPC，执行 `./run target --wbc --enable`。省略 `--body` 的手臂命令使用 `HM_DUAL_BODY_FREE`，允许控制器为满足双手目标自主分配底盘和升降柱运动。显式给出 `--body` 使用 `HM_DUAL_BODY_TRACKING`，需要同时传入两只手的位移。用 `./run sequence --wbc` 可在已经就绪的仿真中单独发送四段动作，建议从初始姿态开始。

需要 LeRobot 时，发目标前在第三个终端运行 `./run record --task "Move both arms and raise the lift."`。按 `2` 开始，动作结束按 `3` 保存，再按 `q` 退出。使用触觉时同样加 `--tactile`。详见[数据定义和回读](recording.md)。最后在终端一按 Ctrl+C 关闭。

## 控制接口与限制

[规划配置](../config/wbc.info)选择全向轮式模型 4。规划模型从同一份 Franka USD 派生，去掉默认配置中三个虚拟关节后通过 xacro 生成。插件建立平面根关节，状态维度为 3 个底盘坐标、1 个升降坐标和 14 个臂关节。末端与躯干位置误差根据仿真反馈和规划模型正运动学计算。四段运动结束时分别测量一次，结果不代表运动途中最大误差。

| 信号 | 用途 |
| --- | --- |
| `/tf` 中的 `world → base_link` | Isaac 实测平面位姿，反馈给 WBC |
| `/isaac/joint_command` | 15 个位置参考，依次为升降柱和两条七轴手臂 |
| `/cmd_vel` | 车体系 vx、vy、ω，经限幅和转向计算驱动两组动力轮。关节或速度命令超过约 0.25 秒未刷新时停止请求底盘运动 |
| `/dual_target/stamped` | 世界系 `nav_msgs/Path`，依次为左 TCP、右 TCP，以及跟踪模式下的 `franka_spine_mounting_point` |
| `/grippers/commands` | 独立的两路夹爪角度，范围 0 至 0.8 rad |
| `/fr3_mobile_mpc_observation` | 18 维 MPC 反馈，时间应持续递增 |

在线检查可在另一终端执行以下命令。期望控制器为 `active`，进入跟踪后 FSM 为 3。三目标模式应看到 `base_state=1`、`body_state=2`、`left_arm_state=right_arm_state=1`。

```bash
./run wbc-ros2 control list_controllers
./run wbc-ros2 topic echo /ocs2_wbc_controller/current_state --once --qos-durability transient_local
./run wbc-ros2 topic hz /fr3_mobile_mpc_observation
```

若启动失败，依次查看 `.run/sim.log`、`.run/controller.log` 和 `.run/activate.log`。出现动态库或 Fast DDS 错误时，先关闭本项目的进程，在干净终端执行 `./scripts/install_wbc.sh --check`。不要在运行期间执行模型生成或离线检查。

本配置只面向 Isaac Sim。控制器执行轮式全身运动学 MPC，输出关节位置和底盘速度。未实现力矩级逆动力学控制、碰撞规避或实机安全保护。仿真中关闭自碰撞，目标须保持可达并避免干涉。
