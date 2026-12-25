"""Launch only the local simulator, ros2_control and OCS2. Own the child groups."""
import argparse
import fcntl
import os
import signal
import subprocess
import sys
import time

from layout import HERE

runtime = HERE / ".run"
runtime.mkdir(exist_ok=True)
children = []


def start(label, args):
    path = runtime / (label + ".log")
    print(f"{label} → {path}", flush=True)
    with path.open("w") as log:
        proc = subprocess.Popen([str(HERE/"run"), *args], cwd=HERE,
                                start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
    children.append((proc, path))
    return path


def check():
    for proc, log in children:
        if proc.poll() is not None:
            raise RuntimeError(f"{log.name} exited ({proc.returncode})\n" + log.read_text(errors="replace")[-1800:])


def wait_for(log, text, timeout=120):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        check()
        if text in log.read_text(errors="replace"):
            return
        time.sleep(.25)
    raise TimeoutError(f"Timed out waiting for {text}. Review {log}")


def close():
    for proc, _ in reversed(children):
        if proc.poll() is not None:
            continue
        for sig, timeout in [(signal.SIGINT, 9), (signal.SIGTERM, 4), (signal.SIGKILL, 3)]:
            try:
                os.killpg(proc.pid, sig)
                proc.wait(timeout)
                break
            except ProcessLookupError:
                break
            except subprocess.TimeoutExpired:
                pass


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--headless', action='store_true')
    p.add_argument('--no-rgb', action='store_true')
    p.add_argument('--tactile', action='store_true')
    p.add_argument('--contact-fixture', action='store_true', help='Add test blocks. Use with --hold')
    p.add_argument('--hold', action='store_true', help='remain in HOLD after activation')
    p.add_argument('--wbc', action='store_true', help='Use the official Five Ages wheel-humanoid plugin')
    p.add_argument('--video', help='Write a new external-view MP4 and JSONL telemetry')
    args = p.parse_args()
    if args.no_rgb and args.tactile:
        p.error('--tactile requires rendering. Remove --no-rgb.')
    if args.contact_fixture and not args.hold:
        p.error('Use --hold with --contact-fixture to keep both TCPs aligned with the blocks.')
    # Keep the descriptor alive for the lifetime of this launcher. Logs and
    # the local ament overlay are shared even across different ROS domains.
    lock = (runtime / 'start.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        p.error('There is already a running FR3 launcher in this directory.')
    if args.wbc and not (HERE/'.deps/wbc/.fr3-wbc-manifest').is_file():
        p.error('WBC is not installed. Run ./scripts/install_wbc.sh first.')
    if not args.wbc and not (runtime/'install/ocs2_arm_controller/local_setup.bash').exists() and not (
            runtime/'install/ocs2_arm_controller/share/ocs2_arm_controller/package.xml').exists():
        subprocess.run([str(HERE/'build_overlay.sh')], check=True)
    sim = start("sim", ["sim"] + [a for a in sys.argv[1:] if a != "--hold"])
    wait_for(sim, "FR3 step 10 ")
    flags = ['--wbc'] if args.wbc else []
    ctrl = start("controller", ["control", *flags])
    wait_for(ctrl, "Configured and activated " + ("ocs2_wbc_controller" if args.wbc else "ocs2_arm_controller"))
    if not args.hold:
        enable = start("activate", ["target", "--enable", *flags])
        pending, _ = children.pop()
        try:
            pending.wait(65)
        finally:
            if pending.poll() is None:
                pending.terminate()
                pending.wait()
        if pending.returncode:
            raise RuntimeError(enable.read_text())
    print("FR3 ready in " + ("HOLD" if args.hold else ("OCS2 WBC" if args.wbc else "OCS2")) + ". Ctrl+C to stop.", flush=True)
    while True:
        check()
        time.sleep(.5)


def interrupted(*_):
    raise KeyboardInterrupt


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, interrupted)
    try:
        main()
    except KeyboardInterrupt:
        pass
    finally:
        close()
