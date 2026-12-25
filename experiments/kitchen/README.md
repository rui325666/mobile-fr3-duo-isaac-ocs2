# Mobile FR3 Duo 在厨房取盘

[原速录像 · 2 分 44 秒，含 10 个章节](https://raw.githubusercontent.com/rui325666/mobile-fr3-duo-isaac-ocs2/main/experiments/kitchen/videos/kitchen.mp4) · [四倍速预览 · 41 秒](https://raw.githubusercontent.com/rui325666/mobile-fr3-duo-isaac-ocs2/main/experiments/kitchen/videos/kitchen-4x.mp4) · [视频文件](videos/) · [验收记录](results/)

[![右手从洗碗机上篮取盘](videos/preview.jpg)](https://raw.githubusercontent.com/rui325666/mobile-fr3-duo-isaac-ocs2/main/experiments/kitchen/videos/kitchen-4x.mp4)

机器人从洗碗机关门状态开始。双臂配合打开门，左手拉出上篮，右手从第 5 槽夹起餐盘，左手托门让上篮回位。底盘转向灶台，右手确认盘子已接触右侧台面后松开。

## 下载和运行

使用 Ubuntu 24.04、NVIDIA RTX、Isaac Sim 5.1.0 独立版和 ROS 2 Jazzy。先按[主项目安装指南](../../README.md#安装)运行一次 Isaac Sim 并退出。安装在非默认位置时，先设置 `FR3_ISAAC`。以下命令在新环境中安装机器人、WBC 和视频依赖。

```bash
git clone https://github.com/rui325666/mobile-fr3-duo-isaac-ocs2.git
cd mobile-fr3-duo-isaac-ocs2
./install.sh --apt --jazzy-snapshot --wbc
sudo apt-get install -y python3-scipy ffmpeg fonts-noto-cjk-extra
```

已有完整 WBC 环境的用户可以从这里开始。在仓库根目录执行以下命令。

```bash
python3 experiments/kitchen/fetch_scene.py
./run kitchen --check
./run kitchen
```

只跑无界面仿真和验收可使用 `./run kitchen --no-video`。只检查对应环境可使用 `./run kitchen --no-video --check`。使用外部 FFmpeg 时，把 `FR3_FFMPEG` 设为支持 libx264 的可执行文件路径。

### 场景来源

下载脚本从 [Mobile-Bimanual-Manipulation v2.1.0](https://github.com/rui325666/Mobile-Bimanual-Manipulation/releases/tag/v2.1.0) 获取 [842 MiB 运行包](https://github.com/rui325666/Mobile-Bimanual-Manipulation/releases/download/v2.1.0/FR3-Duo-Runtime-v2.1.zip)，校验 ZIP 的 SHA-256，仅解出厨房所需的 94 项文件及清单至 `.deps/kitchen-v2.1/`。建议为下载及解包额外留出 2 GiB 磁盘空间。再次运行会校验本地文件。场景使用原项目的[第三方素材说明](https://github.com/rui325666/Mobile-Bimanual-Manipulation/blob/main/THIRD_PARTY_NOTICES.txt)。本仓库未复制第三方 USD、贴图或安装包。

如果已经下载了 ZIP，可运行 `python3 experiments/kitchen/fetch_scene.py --archive /path/to/FR3-Duo-Runtime-v2.1.zip`。如果已解压，直接指定完整资产目录中的入口文件即可。

```bash
export FR3_KITCHEN=/path/to/FR3-Duo-Runtime-v2.1/isaaclab_fr3_duo/assets/kitchen.usda
./run kitchen --check
./run kitchen
```

必须保留同目录的 `manifest.json`、子层和 `vendor/`。录像使用的 v2.0 目录与下载包 v2.1 的厨房清单和 94 项文件校验值一致。机器人由主项目的 Franka 官方完整资产提供，场景以 USD 会话层组合，排除旧版机器人。

## 运行结果

命令打印本轮目录 `.run/kitchen/trial-*/`。每次独立启动 Isaac Sim 和控制器，默认使用本机 ROS 域 93。可通过 `FR3_DOMAIN` 选择未占用的域。请勿同时运行其他 FR3 控制器。核对以下输出。

| 文件 | 内容 |
| --- | --- |
| `audit.json`、`run.json` | 按顺序检查任务和控制器，完整通过时 `verified` 为真 |
| `trace.jsonl`、`events.jsonl` | 实测位姿、接触、关节反馈和 WBC 指令时间 |
| `sim.log`、`controller.log`、`route.log` | 模拟器、控制器、抓取及落台诊断 |
| `scene.mp4`、`kitchen.mp4` | 启用录像时的外部机位和带数据面板的原速版 |
| `videos/` | 验收通过后另存章节版、四倍速版和预览图 |

退出码非零表示任务未通过或程序出错。先看 `audit.json` 中的 `first_failure`，没有该文件时查看上述日志。录像按 30 fps 渲染同一轮仿真记录的 95 个机器人刚体以及门、篮、盘位姿。底部显示 60 Hz 实测数据在对应时刻的采样值。转向时机械臂可能短暂遮挡盘子。静止后物体进入休眠，台面接触指示可能不再亮起。

## 录像与复测

**三轮完整仿真中两轮通过。** 录像和首次复测均通过。整理后使用仓库入口再次测试，餐盘落到台面，但关门、归篮和持盘距离未达标。每轮独立启动，前期调参和分段试验未计入。样本量不足以估计长期成功率。

| 运行 | 最终门角 | 上篮回位偏差 | 盘心水平误差 | 首次承重至两指离盘 | 末两秒漂移 |
| --- | ---: | ---: | ---: | ---: | ---: |
| [录像轮](results/recorded-audit.json) · [控制记录](results/recorded-run.json) | 0.52° | 7.9 mm | 24.5 mm | 1.20 s | 0.0 mm |
| [独立复测](results/retest-audit.json) · [控制记录](results/retest-run.json) | 0.29° | 6.2 mm | 23.5 mm | 1.15 s | 0.0 mm |
| [仓库入口复测](results/checkout-audit.json) · [控制记录](results/checkout-run.json) | 79.97° | 43.0 mm | 23.9 mm | 未通过持盘检查 | 0.006 mm |

第三轮运行 `./run kitchen --no-video` 时，示范第 69 秒对应的左手 TCP 目标高度为 96 mm，前两轮实测约 98 mm，第三轮为 310 mm。左手错过门板下方，后续推回了部分上篮。右手两指中点距盘心最大 100.76 mm，超过 100 mm 上限。虽有触台和脱离记录，验收程序仍返回非零退出码。当前脚本会继续执行后续动作，最终对整轮判定。复现时请检查 `run.json` 中的 `verified` 字段。

原速版中，00:42 门打开至 77°，01:10 上篮拉出超过 240 mm，01:27 右手双指接触盘子，01:38 抬起端平，02:01 关门归篮，02:38 盘子接触台面，02:39 松开餐盘。通过的两轮从端平至台面承重均未采到右手两指同时失去接触的情况。

## 控制与验收边界

- [参考轨迹](reference.npz)来自 `kitchen_full_plate_cycle_30hz` 示范。仅保留升降、腕姿、夹爪指令、底盘位姿、双指中点和盘心参考。无需原始 LeRobot 数据集。控制器根据示范重算新夹爪目标，使用仿真反馈修正对准、找平、再抓取和松爪时机。
- [轨迹控制](route.py)以 60 Hz 发送双手与躯干的世界坐标目标。Five Ages OCS2 使用 `HM_DUAL_BODY_TRACKING` 模式，轮组跟踪 `/cmd_vel`，夹爪独立控制。PhysX 以 240 Hz 解算门、篮及盘子的运动，无物体绑定或搬运过程中的位姿写入。视频离线回放时不运行物理求解。
- [物理验收](audit.py)检查闭门起步、开门至少 77° 持续一秒、拉篮超过 240 mm、双指持盘抬高超过 120 mm 并端平至 15° 以内。持盘关门须小于 4°，上篮偏差小于 25 mm 并持续一秒。搬运中右指中点距盘心须小于 100 mm，连续丢失接触最多 5 个采样点。台面先承重，再松爪。最终盘心距平面目标 (1.27, 1.99) m 小于 120 mm，高度 0.802 ± 0.006 m，倾角小于 1°，末两秒漂移小于 1 mm。
- **仅用于仿真。** 本实验使用物体真实位姿和碰撞反馈。指面静摩擦 1.5、动摩擦 1.2，夹爪驱动刚度 4、阻尼 0.06。录像轮在夹门把手时出现约 477 N 的指尖瞬时峰值，搬运时指尖中点距盘心最大 99.11 mm，接近验收上限。未做实机安全或视觉闭环验证。

[输入版本与参数](results/provenance.json) · [文件校验值](SHA256SUMS)
