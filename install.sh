#!/usr/bin/env bash
# Bootstrap all components, keeping ROS, Isaac Sim and LeRobot Python separate.
set -eo pipefail
cd -- "$(dirname -- "$0")"
usage() {
    cat <<'HELP'
Usage: ./install.sh [--apt [--jazzy-snapshot]] [--no-tactile | --control-only]
  default           Existing compatible Jazzy system, all project components
  --apt             Install OS dependencies via apt (uses sudo)
  --jazzy-snapshot  With --apt on a fresh Ubuntu 24.04 machine, use the
                    signed Jazzy 2026-04-13 snapshot for this apt invocation
  --no-tactile      Build controllers and LeRobot, skip TacEx
  --control-only    Build controllers and model, skip recorder and TacEx
Set FR3_ISAAC to the absolute path of an installed Isaac Sim 5.1.0 standalone.
See README.md and docs/ros.md before selecting a system package source.
HELP
}
apt=false
snapshot=false
rec=true
touch=true
for arg in "$@"; do
    case "$arg" in
        --apt) apt=true ;;
        --jazzy-snapshot) snapshot=true ;;
        --no-tactile) touch=false ;;
        --control-only) rec=false; touch=false ;;
        --help|-h) usage; exit 0 ;;
        *) usage >&2; exit 2 ;;
    esac
done
args=()
if $apt; then args+=(--apt); fi
if $snapshot; then
    $apt || { echo 'Use --jazzy-snapshot with --apt only.' >&2; exit 2; }
    args+=(--jazzy-snapshot)
fi
if [[ "$PWD" == *[[:space:]]* ]]; then
    echo "Choose a checkout path without whitespace for colcon." >&2
    exit 2
fi
export FR3_ISAAC="${FR3_ISAAC:-$HOME/isaac-sim-standalone-5.1.0}"
if [[ "$FR3_ISAAC" != /* || ! -x "$FR3_ISAAC/python.sh" ||
      ! -d "$FR3_ISAAC/exts/isaacsim.ros2.bridge/jazzy/rclpy" ]] ||
   ! grep -q '^5\.1\.0' "$FR3_ISAAC/VERSION"; then
    echo "Set FR3_ISAAC to your Isaac Sim 5.1.0 standalone root (including the Jazzy bridge)." >&2
    exit 1
fi
echo '==> ROS 2 and OCS2'
./scripts/install_ros.sh "${args[@]}" --no-overlay
echo '==> Verify the Franka archive and generate the URDF'
./scripts/install_assets.sh
echo '==> Build the three ros2_control packages'
./build_overlay.sh
if $rec; then
    echo '==> LeRobot'
    ./scripts/install_lerobot.sh
fi
if $touch; then
    echo '==> TacEx'
    ./scripts/install_tactile.sh
fi
echo '==> Offline checks'
checks=()
if ! $rec; then checks+=(--control-only); fi
./run doctor "${checks[@]}"
if $touch; then
    echo 'Ready. Try ./run verify'
elif $rec; then
    echo 'Ready. Try ./run verify --no-tactile'
else
    echo 'Ready. Try ./run start --headless --no-rgb'
fi
