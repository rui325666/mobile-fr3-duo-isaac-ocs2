# 四路 GelSight 触觉仿真

移动双臂和 OCS2 控制可以单独运行。需要同时采集四个指尖的触觉 RGB 图像时，再安装此组件。

## 安装

适用环境为 Linux x86_64 上的 Isaac Sim 5.1.0 独立版，使用其自带的 Python 3.11、PyTorch 2.7.0+cu128 和 torchvision。下载需要 `curl`、`sha256sum`。在项目根目录执行以下命令。如果 Isaac Sim 安装在其他目录，请先修改第一行。

```bash
export FR3_ISAAC="$HOME/isaac-sim-standalone-5.1.0"
./scripts/install_tactile.sh
```

[安装脚本](../scripts/install_tactile.sh)通过 HTTPS 下载以下公开依赖。所有下载都按 SHA-256 验证。文件只写入项目的 `.deps/`，不会替换 Isaac Sim 自带的 PyTorch。

| 内容 | 版本和来源 | 存放位置 |
| --- | --- | --- |
| TaximTorch 光学后端与许可证 | [TacEx 的 f2051944 提交](https://github.com/DH-Ng/TacEx/tree/f2051944e469a961241271fbf6fb60e272fc336b/source/tacex/tacex/simulation_approaches/gpu_taxim/sim) | `.deps/TacEx/source/tacex/` |
| GelSight Mini 标定数据 | [同一提交的 640×480 标定目录](https://github.com/DH-Ng/TacEx/tree/f2051944e469a961241271fbf6fb60e272fc336b/source/tacex_assets/tacex_assets/data/Sensors/GelSight_Mini/calibs/taxim/640x480) | `.deps/TacEx/source/tacex_assets/` |
| torch-scatter | [PyG 的 2.1.2+pt27cu128，CPython 3.11](https://data.pyg.org/whl/torch-2.7.0%2Bcu128.html) | `.deps/wheels/` 和 `.deps/torch-scatter/` |

脚本最后用 CPU 加载标定并检查四路无接触输入的输出尺寸与有限性。看到 `Taxim CPU check passed` 表示光学后端可用。此检查不启动 Isaac Sim，实际相机、显卡与物体接触还需单独验证。中断后可重新运行脚本，校验通过的下载会复用。第三方文件请留在本机，并遵循上游许可。

已有可信的 TacEx 源码及标定时，可在安装和运行前执行 `export TACEX_ROOT=/绝对路径/TacEx`。脚本会跳过 TacEx 下载，保持该目录不变，仍在项目内安装 torch-scatter。指定目录应包含 `source/tacex/` 和 `source/tacex_assets/`，支持标定子目录 `calibs/taxim/640x480` 和 `calibs/640x480`。自备目录由用户管理，脚本不会按默认版本校验。恢复默认配置可执行 `unset TACEX_ROOT` 后重跑安装脚本。

## 启动与验证

先按[项目说明](../README.md)准备机器人资产、ROS 2 和控制器。在项目根目录启动带触觉的仿真。

```bash
./run start --tactile
```

无界面运行可追加 `--headless`。触觉依赖渲染，不能同时使用 `--no-rgb`。在另一个终端运行 `./run ros2 topic hz /gelsight_left_left` 检查数据流。录制时也要向 `./run record` 传入 `--tactile`。

安装好录制依赖后，先按 Ctrl+C 退出已运行的仿真，再单独执行接触测试。它会在仿真中加入固定测试块，保持双臂姿态，闭合夹爪并检查录制结果。

```bash
./run verify --contact
```

## 数据含义与限制

四路 ROS 2 消息均为 `sensor_msgs/msg/Image`，编码为 `rgb8`，每帧宽 160、高 120。话题中第一个方向代表机械臂，第二个方向代表夹爪手指。

| 左臂 | 右臂 |
| --- | --- |
| `/gelsight_left_left` | `/gelsight_right_left` |
| `/gelsight_left_right` | `/gelsight_right_right` |

[触觉模块](../tactile.py)以 Robotiq 指尖碰撞网格的内侧平面定位四个深度相机。它在同一物理步中临时隐藏挡住光路的指尖视觉网格，读取 24–34 mm 范围的深度，再还原可见性。碰撞几何保持不变。额外渲染会增加显存占用并降低实际运行速度。

四个指尖分别使用 PhysX 测得的净接触力大小，按 10 N/mm 估算压入量，上限 2 mm。可见物体表面的深度决定图像中压入区域，TaximTorch 用 GelSight Mini 标定把高度图转换为 RGB。无接触时可以看到标定背景。指尖是刚体，接触力包含侧向载荷，压入刚度是仿真假设。图像适合作为仿真观测，不能直接当作实物压力读数或软体形变真值。
