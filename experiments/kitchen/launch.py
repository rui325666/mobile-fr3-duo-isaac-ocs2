"""Run the complete closed-door kitchen experiment with an isolated ROS domain."""
import argparse
import fcntl
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT))
import start as launcher


def stop(*_):
    raise KeyboardInterrupt


def run_trial():
    launcher.start("sim", ["kitchen-sim", "--headless", "--no-rgb", "--wbc"])
    launcher.wait_for(launcher.runtime / "sim.log", "FR3 step 10 ", 180)
    ctrl = launcher.start("controller", ["control", "--wbc"])
    launcher.wait_for(ctrl, "Configured and activated ocs2_wbc_controller")
    route_log = launcher.start("route", ["kitchen-route"])
    route, _ = launcher.children.pop()
    try:
        while route.poll() is None:
            launcher.check()
            try:
                route.wait(timeout=.5)
            except subprocess.TimeoutExpired:
                pass
        if route.returncode:
            raise RuntimeError(f"Kitchen route failed. See {route_log}")
    finally:
        launcher.children.append((route, route_log))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--no-video", action="store_true", help="Skip the offline video render")
    parser.add_argument("--check", action="store_true", help="Validate setup without launching Isaac")
    args = parser.parse_args()
    kit = Path(os.environ.get("FR3_ISAAC", Path.home() / "isaac-sim-standalone-5.1.0")) / "python.sh"
    scene = Path(os.environ.get("FR3_KITCHEN", ROOT / ".deps/kitchen-v2.1/kitchen.usda")).expanduser().resolve()
    if scene.is_file() and scene.name == "kitchen.usda":
        from fetch_scene import verify
        verify(scene.parent)
    if not scene.is_file():
        parser.error("Missing kitchen.usda. Run python3 experiments/kitchen/fetch_scene.py or set FR3_KITCHEN.")
    lerobot = Path(os.environ.get("FR3_LEROBOT", ROOT / ".deps/lerobot")) / "bin/python"
    files = [kit, ROOT / ".deps/wbc/.fr3-wbc-manifest", ROOT / "model/fr3_mobile.urdf",
             HERE / "reference.npz", Path("/opt/ros/jazzy/setup.bash")]
    if not args.no_video:
        files += [lerobot, Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Medium.ttc")]
        if not shutil.which(os.environ.get("FR3_FFMPEG", "ffmpeg")):
            parser.error("Install FFmpeg or set FR3_FFMPEG to the executable.")
    for path in files:
        if not path.is_file():
            parser.error(f"Missing {path}. See experiments/kitchen/README.md")
    if args.check:
        print(f"Kitchen preflight passed. Scene: {scene}")
        return

    os.environ.update(KITCHEN=str(scene), FR3_DOMAIN=os.environ.get("FR3_DOMAIN", "93"),
                      SUB="4", MU="1.5", KP="4", KD=".06")
    os.environ.pop("PREVIEW", None)
    folder = ROOT / ".run/kitchen"
    folder.mkdir(parents=True, exist_ok=True)
    trial = Path(tempfile.mkdtemp(dir=folder, prefix="trial-"))
    os.environ["TRIAL"] = str(trial)
    launcher.runtime = trial
    print(f"Trial: {trial}", flush=True)
    signal.signal(signal.SIGTERM, stop)
    with (ROOT / ".run/start.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            parser.error("Another FR3 launcher is still running")
        try:
            run_trial()
        finally:
            launcher.close()

    for name in ("trace.jsonl", "events.jsonl"):
        if not (trial / name).is_file() or not (trial / name).stat().st_size:
            raise RuntimeError(f"No samples in {trial / name}")
    result = subprocess.run([sys.executable, HERE / "audit.py", trial / "trace.jsonl",
                             "-o", trial / "audit.json"])
    if result.returncode not in (0, 1):
        return result.returncode
    verification = subprocess.run([sys.executable, HERE / "check_run.py", trial])
    if not args.no_video:
        with (trial / "render.log").open("w") as log:
            subprocess.run([kit, HERE / "replay.py"], stdout=log, stderr=subprocess.STDOUT, check=True)
        subprocess.run([lerobot, HERE / "render.py", trial, trial / "kitchen.mp4"], check=True)
        if not verification.returncode and not result.returncode:
            dest = trial / "videos"
            dest.mkdir()
            subprocess.run([lerobot, HERE / "movies.py", trial, dest], check=True)
    return result.returncode or verification.returncode


if __name__ == "__main__":
    sys.exit(main())
