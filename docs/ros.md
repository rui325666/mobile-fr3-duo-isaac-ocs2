# ROS 2 Jazzy 与 OCS2

在 Ubuntu 24.04 amd64 上，从仓库根目录以普通用户运行。编译使用系统的 `/usr/bin/python3` 和 `/opt/ros/jazzy`。仿真、录制分别使用自己的 Python 环境。控制器仅连接 Isaac Sim。

## 选择安装方式

| 环境 | 命令 |
| --- | --- |
| 已安装下列依赖，Pinocchio 3.x | `./scripts/install_ros.sh` |
| 已配置 Jazzy 软件源，可提供 Pinocchio 3.x，需安装缺失依赖 | `./scripts/install_ros.sh --apt` |
| 全新 Ubuntu 24.04，选择使用官方 Jazzy 2026-04-13 快照 | `./scripts/install_ros.sh --apt --jazzy-snapshot` |

仅 `--apt` 会调用 `sudo apt-get`，安装编译工具、colcon、ROS 2 Jazzy、ros2_control、Fast DDS、Pinocchio、HPP-FCL、消息与 TF 支持，以及 Python venv、NumPy、SciPy 和 FFmpeg 等。完整包名见 [install_ros.sh](../scripts/install_ros.sh)。脚本不执行系统升级，不允许卸载包或自动降级已有的 Pinocchio。

### 为什么提供可选快照

本项目在 ROS 2 Jazzy、ros2_control 4.44.0、Pinocchio 3.8.0 和 HPP-FCL 2.4.5 上验证过。部分 [Jazzy 软件源](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) 已提供 Pinocchio 4 和 Coal。此处锁定的 OCS2 源码使用 Pinocchio 3 和 HPP-FCL。安装前可检查版本。

```bash
apt-cache policy ros-jazzy-pinocchio ros-jazzy-ros2-control
```

未安装 ROS 的新机器可显式选择 [2026-04-13 官方快照](http://snapshots.ros.org/jazzy/2026-04-13/ubuntu/dists/noble/)，其中包括 Pinocchio 3.9.0、HPP-FCL 2.4.5 和 ros2_control 4.44.0。快照已核对仓库签名，并用空软件包状态模拟过依赖解析。上述完整联调使用的是 3.8.0。若当前系统已有 Pinocchio 4，建议在独立的 Ubuntu 24.04 环境部署，避免改变其他 ROS 项目使用的库。

`--jazzy-snapshot` 仅对本次 APT 操作生效。脚本从 Ubuntu 密钥服务器取回 ROS 快照公钥，APT 限定签名指纹为 `4B63CF8FDE49746E98FA01DDAD19BAB3CBF125EA`。安装时使用临时软件源列表，保留 Ubuntu 自身的主仓库和 Universe，不在 `/etc/apt` 添加永久配置。若下载或签名校验失败，检查网络连接和系统时间，保留签名校验。日后升级 ROS 时，先确认 Pinocchio 主版本，再重新编译。

## 构建与验证

首次运行自动下载两个公开源码包，校验 SHA-256 后解压到 `.deps/ros2_ws/src`。已下载归档保存在 `.deps/cache`。重复运行会复用同一版本的源码并增量编译。基础工作区仅构建 OCS2 移动操作器、求解器、ROS 接口、控制器公共库及其依赖，共 15 个包。默认每次编译一个包，包内并行度为 2，内存紧张时可设 `FR3_BUILD_JOBS=1`。

随后 [build_overlay.sh](../build_overlay.sh) 在 `.run` 内针对本机 Jazzy 头文件构建 `topic_based_ros2_control`、`arms_controller_common` 和 `ocs2_arm_controller`。单独运行基础构建或更新控制器时可分步执行。

```bash
./scripts/install_ros.sh --no-overlay
./build_overlay.sh
./scripts/install_assets.sh
./run control --check
```

若此前已经按表中的命令安装，直接从 `./scripts/install_assets.sh` 开始。检查命令会核对规划模型中的 18 维关节顺序并打印模型包、控制器和 ROS 话题接口的安装路径，不会启动仿真。仿真与控制启动后可在另一终端检查控制器状态。

```bash
./run ros2 control list_controllers
./run ros2 topic hz /fr3_mobile_mpc_observation
```

控制器应显示 `ocs2_arm_controller` 为 `active`。激活后初始状态为 HOLD，切入 OCS2 跟踪状态后才会发布 MPC 观测。使用 `./run ros2` 可保持与仿真相同的 ROS 域和本机发现配置。

## 固定版本与适配

* [Five Ages 的 arms_ros2_control](https://github.com/fiveages-sim/arms_ros2_control/tree/6d06a354c5e32ba8647c8017e2a9c481b82c7ef4) 固定在 `6d06a354c5e32ba8647c8017e2a9c481b82c7ef4`。公开版本中 `JointTrajectoryManager` 对可选的 `lina_planning` 类型有两处无条件引用。脚本只在解压的副本上为声明和实现补上 `HAS_LINA_PLANNING` 条件编译保护。
* [legubiao 的 ocs2_ros2](https://github.com/legubiao/ocs2_ros2/tree/b6268687e908a781ce73a5514cb37eabc297097e) 固定在 `b6268687e908a781ce73a5514cb37eabc297097e`。关闭上游示例测试，免下载示例模型。两个仓库都不递归初始化子模块，无需私有仓库或 SSH 密钥。
* OCS2 使用双臂运动学 MPC，联合规划底盘平面 3 轴、升降柱和双臂 14 轴，输出位置参考。夹爪由独立命令控制。该默认源码构建与[可选的轮式 WBC 运行环境](wbc.md)分开。WBC 使用上游标准二进制包，包含 `ocs2_wbc_controller` 和 `ocs2_wheel_humanoid`。两种配置都使用关节位置接口。
* 目录中有中文时，脚本在本地构建目录复制 Jazzy 的 `rosidl_adapter` CMake 配置，指定 UTF-8 读取生成文件列表，避免消息路径被截断。未使用该参数的包可能输出 `rosidl_adapter_DIR` 未使用提示。构建成功以 colcon 的完成包数和退出码为准。

## 复用其他工作区

已有相同版本、已经编译的 Jazzy 工作区时，可以在各终端设置绝对路径。该目录应包含 `install/local_setup.bash`、`src/arms_ros2_control` 及上文说明的基础包，源码还须支持在缺少可选规划库时构建。

```bash
export FR3_ROS_WS="$HOME/ros2_ws"
./scripts/install_ros.sh
./run control --check
```

此模式只检查基础包并在项目内构建控制器，外部工作区的源码保持原样。执行 `unset FR3_ROS_WS` 后会重新使用本项目的 `.deps/ros2_ws`。更换工作区或移动仓库后，若 CMake 提示旧路径，请先备份并移走旧的 `.run` 和项目内 `.deps/ros2_ws/build`、`.deps/ros2_ws/install`，再重新构建。
