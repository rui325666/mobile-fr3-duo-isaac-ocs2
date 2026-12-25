# 录制与校验 LeRobot 数据

录制器将双臂、底盘、升降柱、夹爪、力反馈和相机画面写入本地 LeRobot v3.0 数据集。项目自带 [53 维状态与 20 维动作定义](../fr3_schema.py)，可以从空目录开始录制。录制和校验均可离线运行，不需要登录 Hugging Face。

## 环境

先完成[项目安装](../README.md)，包括 ROS 2 Jazzy 和模型生成。单独配置录制器时，Ubuntu 24.04 x86_64 上需要系统 Python 3.12、`python3-venv`、`ros-jazzy-pinocchio`、`ros-jazzy-rclpy`、`ros-jazzy-sensor-msgs`。在项目根目录执行以下命令。

```bash
./scripts/install_lerobot.sh
```

脚本在 `.deps/lerobot` 建立虚拟环境，首次安装需要联网，安装后约占 1.5 GB。Pinocchio 和 ROS 消息绑定来自 Jazzy。相机视频使用 PyAV 和 AV1，录制侧使用 CPU 版 PyTorch 2.7.1、torchvision 0.22.1。脚本固定 [LeRobot 提交 55e752f0](https://github.com/huggingface/lerobot/tree/55e752f0c2e7fab0d989c5ff999fbe3b6d8872ab) 并校验源码压缩包的 SHA-256。该提交的软件包版本标记为 0.3.4，数据格式为 v3.0。安装范围为录制、读取和预览所需的依赖，训练策略需要另行配置。

已有兼容环境时，在录制和校验使用的终端中把 `FR3_LEROBOT` 设为该环境的绝对目录，目录内应有 `bin/python`。设置后运行安装脚本只检查环境，不修改它。执行 `unset FR3_LEROBOT` 恢复项目默认值。

如需离线自检，在模型生成后运行下面的命令。测试会在临时目录中用合成 ROS 消息写入两段 30 帧数据，分别覆盖普通录制和四路触觉录制，并读回视频与 Parquet。无需启动 ROS 节点或 Isaac Sim。

```bash
source /opt/ros/jazzy/setup.bash
HF_DATASETS_CACHE="$PWD/.run/hf_datasets" "${FR3_LEROBOT:-$PWD/.deps/lerobot}/bin/python" -m unittest -v test_record
```

## 录制示例

在终端一启动仿真和控制器，等到输出 `FR3 ready in OCS2`。使用 `--headless` 仍会渲染相机，`--no-rgb` 会关闭录制所需的图像流。

```bash
./run start --headless
```

在终端二录制 300 帧。默认采样率为每仿真秒 30 帧，300 帧约需 10 秒仿真时间。每次启动录制器都会新建 `v1`、`v2` 等版本目录。

```bash
./run record --frames 300 --output-dir dataset/reach --task "Reach with both arms"
```

等到终端二输出 `1 synchronized frames` 后，在终端三发送动作。

```bash
./run target --demo
```

去掉 `--frames` 可在同一版本内交互录制多段。输入 `2` 并回车开始，`3` 保存当前片段，`1` 丢弃本段，`4` 在桌面会话中回看最近保存的一段，`q` 退出。需要触觉图像时，先按[触觉说明](tactile.md)安装 TacEx，再给 `start` 和 `record` 都加上 `--tactile`。

## 采样与字段

录制器按纳秒时间戳匹配 `/isaac/joint_states`、`/isaac/applied_command`、`/isaac/forces`、三路 RGB 和已启用的触觉流。状态对应第 k 步结束，动作对应接下来一步提交的驱动参考。允许用 `--fps` 指定相机频率的正整数因数。缺失同步帧或长时间没有完整数据时，当前片段会被丢弃，`--frames` 模式会以非零状态退出。等待超时按现实时间计，默认 30 秒，可以通过 `--timeout` 调整。

索引从 0 开始。TCP 位姿为相对于当前 `base_link` 的 xyz 米坐标和 xyzw 单位四元数。双臂均按左、右顺序排列。

| 字段 | 索引 | 内容 |
| --- | --- | --- |
| observation.state | 0–14 | 左、右各七个关节角，升降柱位置 |
| observation.state | 15–30 | 两个实测 TCP 位姿，两个夹爪角 |
| observation.state | 31–36 | 相对本段初始底盘坐标系的 x、y、偏航角，当前车体坐标系的 vx、vy、ω |
| observation.state | 37–48 | 左、右关节 7 子坐标系下的三轴反力与三轴力矩，含重力及惯性 |
| observation.state | 49–52 | 四个刚性指尖与所有物体的净接触力模长，顺序为左夹爪左、右指，右夹爪左、右指 |
| action | 0–13 | 从驱动参考关节位置正向计算的左右 TCP 目标 |
| action | 14–19 | 两个夹爪目标角，车体速度 vx、vy、ω，升降柱目标位置 |

录制器对状态、动作、力和图像请求 ROS 2 的 `RELIABLE` 传输。使用外部发布器时，也要为这些话题提供可靠传输。日志中出现 `Missing topics` 时，可用 `./run ros2 topic info -v /rgb_head` 检查对应话题的发布器和 QoS 设置。只有时间戳匹配的实际帧才会保存。

每段的 `meta/capture_XXXXXX.json` 保存原始时间戳、坐标系、数据来源和各维单位。三路 256 × 256 RGB 视频来自头部和双腕。可选的四路 160 × 120 触觉图像以 PNG 存入 Parquet，另含仿真时间。触觉图像来自未标定的光学仿真，不能作为实物接触力标定依据。

## WBC 录制

[轮式 WBC](wbc.md) 沿用上表。启动和发目标分别用 `./run start --wbc --headless --tactile` 与 `./run target --wbc --demo --seconds 3`。录制和校验命令保持不变。动作的底盘速度取自桥接层交给轮组运动学的限幅速度。躯干与双 TCP 的世界系规划目标不会替换数据集中的驱动参考。外部演示相机仅用于 MP4，不进入数据集。

## 校验

将下列路径替换为录制器打印的实际版本目录。默认校验只使用项目内置定义，并逐帧解码视频、核对时间戳、状态动作维度、四元数和可选的触觉图片。只有显式传入 `--reference` 才会读取另一个数据集的 `meta/info.json`，用于额外比较字段名、类型和尺寸。纯 RGB 录制也可以与带触觉的参考集比较共有字段。

```bash
./run audit dataset/reach/v1
./run audit dataset/reach/v2 --reference dataset/reach/v1
```

`--contact` 用于带触觉的接触验证片段。四个指尖各自都必须出现低于 0.01 N 的空载帧，后续出现高于 0.1 N 的帧且图像有变化。自由空间运动无需此选项。要自动运行接触夹具、录制和校验，先关闭正在运行的仿真，再执行 `./run verify --contact`。
