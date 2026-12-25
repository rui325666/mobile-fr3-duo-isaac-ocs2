# Mobile FR3 Duo on Isaac Sim 5.1

[中文说明](../README.md)

Run the mobile base, lift and both arms with an 18-coordinate OCS2 kinematic MPC. The two Robotiq grippers take independent position commands. Record local LeRobot v3 episodes with 53 state and 20 action values, three RGB cameras, two wrist wrenches, four fingertip contact forces and optional simulated tactile images.

[Kitchen task and results](../experiments/kitchen/) · [41-second video](https://raw.githubusercontent.com/rui325666/mobile-fr3-duo-isaac-ocs2/main/experiments/kitchen/videos/kitchen-4x.mp4) · [Full video with contact measurements](https://raw.githubusercontent.com/rui325666/mobile-fr3-duo-isaac-ocs2/main/experiments/kitchen/videos/kitchen.mp4)

With WBC installed, add `python3-scipy`, `ffmpeg` and `fonts-noto-cjk-extra`. From the repository root run `python3 experiments/kitchen/fetch_scene.py` and then `./run kitchen`. Use `./run kitchen --no-video` for physics and verification only. The scene download is about 842 MiB. This simulation uses ground-truth poses and contacts.

## Prerequisites

Use **Ubuntu 24.04 x86_64** and an NVIDIA RTX GPU with a [compatible driver](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/requirements.html). Install Git, curl and unzip. Download the [Isaac Sim 5.1.0 Linux x86_64 standalone build](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/download.html) and follow [NVIDIA's workstation setup](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_workstation.html). Complete the first launch, then quit Isaac Sim. This integration targets the legacy 5.1 runtime even though the Franka package is labelled Isaac Sim 6. Other runtimes are untested.

Use a new shell without another ROS overlay. Set `FR3_ISAAC` in **each** terminal if the install directory differs from the default below. It must contain `python.sh`, `VERSION` and the Jazzy bridge.

```bash
export FR3_ISAAC="$HOME/isaac-sim-standalone-5.1.0"
git clone https://github.com/rui325666/mobile-fr3-duo-isaac-ocs2.git
cd mobile-fr3-duo-isaac-ocs2
```

Use a path without spaces. Choose **one** installation command.

| Starting point | Command |
| --- | --- |
| Fresh Ubuntu 24.04 with no ROS installation | `./install.sh --apt --jazzy-snapshot` |
| ROS 2 Jazzy with Pinocchio 3.x and all build prerequisites already installed | `./install.sh` |

Run the script as a regular user. Only `--apt` invokes sudo to install OS packages. The explicit snapshot option selects a signed ROS Jazzy repository dated 2026-04-13 for this apt invocation only. It provides Pinocchio 3.9.0. The headless simulation test used 3.8.0. If you have Pinocchio 4.x, use a separate 24.04 environment. The script will not downgrade it. See [ROS setup details](ros.md).

The script downloads pinned public sources, verifies the [Franka release](https://github.com/frankarobotics/franka_simulation/releases/tag/v0.1.0), generates a local URDF, compiles the controllers and installs isolated recorder and tactile dependencies. The robot, Python environments, binaries and recordings stay on your machine. No GitHub or Hugging Face login is needed. Set `FR3_BUILD_JOBS=1` for a lower peak memory footprint during compilation.

## Optional Five Ages whole-body MPC

Add `--wbc` to your install command above. On an existing full installation with Jazzy xacro, run `./scripts/install_wbc.sh`. This extracts the upstream [standard release](https://github.com/fiveages-sim/arms_ros2_control/releases/tag/v1.6.0) with `ocs2_wbc_controller` and `ocs2_wheel_humanoid` into `.deps/wbc`. The private source submodules are unnecessary for running the plugin. Its Pinocchio 4.1 and ROS libraries are scoped to WBC processes.

Run `./run verify --wbc` for a LeRobot motion test or `./run verify --wbc --contact` for the fixed-block test in HOLD. Run `./run wbc-demo` separately to reproduce the [four-waypoint video](wbc-demo.mp4) with FFmpeg and the recorder environment. For interactive use, append `--wbc` to both `start` and `target`, leaving `record` unchanged. The plugin sends a mobile-base twist and 15 joint positions. The [three-pose example](wbc.md) uses world-frame left TCP, right TCP and body references.

## Verify the complete stack

With no other simulation running, execute these commands sequentially in the repository root.

```bash
./run doctor
./run verify
./run verify --contact
```

The first command checks kinematics and offline recording. Each online test starts and stops its own headless simulation and writes 180 frames under `dataset/verification/`. Expect a final `Passed` message with a result directory containing `tracking.json`, `audit.txt` and the `v1/` dataset. Motion verification checks that both hands track a 5 cm forward and 4 cm upward displacement within 15 mm, with movement of the base and lift. Contact verification holds both arms and closes both grippers around fixed blocks, checking force and optical changes at all four fingertips.

To skip TacEx, append `--no-tactile` during installation and use `./run verify --no-tactile`. To skip recording too, install with `--control-only`, then use `./run start --headless --no-rgb` and the target command below in another terminal.

## Record an episode

Run the following commands in **three separate terminals** from the repository root.

1. Run `./run start --headless --tactile` and wait for `FR3 ready in OCS2`. Omit `--headless` to request a GUI.
2. Run `./run record --tactile --task "Move both hands forward and up."`. Enter `2` and wait for the first synchronized frame.
3. Run `./run target --demo --seconds 3`. After the measurement ends, enter `3` in the recorder terminal to save, then `q` to exit. Stop the launcher with Ctrl+C.

Validate the actual output directory with `./run audit dataset/v1`. Each recorder launch creates a new version. Use `--frames 300` to start recording immediately and save ten simulated seconds. For RGB-only recording omit both `--tactile` flags.

The state and images at each completed tick are paired with the drive references for the next physics step. Poses are relative to the floor-level base, with xyzw quaternions. Three 256 × 256 videos cover the ZED left eye and both D405 wrist cameras. Four optional 160 × 120 tactile images use depth and measured rigid fingertip forces with a TaximTorch optical approximation. They are uncalibrated estimates. The 30 Hz sample rate uses simulation time.

This setup is for simulation only. It does not implement torque-level whole-body control or collision avoidance, and robot self-collisions are disabled. ROS discovery defaults to localhost on domain 86. Check `.run/sim.log`, `.run/controller.log` and `.run/activate.log` on startup failures.
