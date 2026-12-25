"""Run one local Isaac Sim recording and check the resulting LeRobot data."""
import argparse
import json
from pathlib import Path
import signal
import subprocess
import time

from layout import HERE


def await_line(proc, path, match, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if proc.poll() is not None:
            raise RuntimeError(f'{path.name} exited early. See {path}')
        if match in path.read_text(errors='replace'):
            return
        time.sleep(.1)
    raise TimeoutError(f'Waiting for {match} in {path}')


def stop(proc):
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        proc.wait(timeout=45)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--contact', action='store_true')
    group.add_argument('--no-tactile', action='store_true', help='Motion and RGB without TacEx')
    parser.add_argument('--wbc', action='store_true', help='Run and verify the Five Ages OCS2 WBC controller')
    parser.add_argument('--output-dir', type=Path, default=HERE/'dataset'/'verification')
    args = parser.parse_args()
    root = args.output_dir.resolve()
    root.mkdir(parents=True, exist_ok=True)
    contact = args.contact
    prefix = ('wbc_' if args.wbc else '') + ('contact_' if contact else 'motion_')
    folder = root / (prefix + time.strftime('%Y%m%d_%H%M%S'))
    folder.mkdir()
    print('Test folder', folder)
    run = str(HERE/'run')
    tactile = [] if args.no_tactile else ['--tactile']
    controller = ['--wbc'] if args.wbc else []
    sim_args = ['--hold', '--contact-fixture'] if contact else []
    target = ['--grip', '0.47', '0.47', '--seconds', '2.5'] if contact else ['--demo', '--seconds', '3']
    task = ('Close both Robotiq grippers on the fixed test blocks.' if contact else
            'Move both hands 5 cm forward and 4 cm up while closing the grippers partway.')
    with (folder/'start.log').open('w') as log:
        sim = subprocess.Popen([run, 'start', '--headless', *controller, *tactile, *sim_args],
                               start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
    try:
        await_line(sim, folder/'start.log', 'FR3 ready in', 360)
        print('Ready. Starting recorder.')
        with (folder/'record.log').open('w') as log:
            rec = subprocess.Popen([run, 'record', '--frames', '180', *tactile, '--task', task,
                                    '--output-dir', str(folder)], start_new_session=True,
                                   stdout=log, stderr=subprocess.STDOUT)
        try:
            await_line(rec, folder/'record.log', 'synchronized frames', 75)
            print('Recording. Sending target.')
            with (folder/'target.log').open('w') as log:
                subprocess.run([run, 'target', *controller, *target], check=True, timeout=100,
                               stdout=log, stderr=subprocess.STDOUT)
            report = HERE/'.run'/('target.json' if contact else 'demo.json')
            result = json.loads(report.read_text())
            (folder/'tracking.json').write_text(report.read_text())
            if rec.wait(timeout=120) != 0:
                raise RuntimeError('Recording failed. See ' + str(folder/'record.log'))
        finally:
            stop(rec)
    finally:
        stop(sim)
    audit = subprocess.check_output([run, 'audit', str(folder/'v1'), *(['--contact'] if contact else [])], text=True)
    print(audit)
    (folder/'audit.txt').write_text(audit)
    stamps = json.loads((folder/'v1/meta/capture_000000.json').read_text())['stamp_ns']
    if not (stamps[0] / 1e9 <= result['start_s'] < result['end_s'] <= stamps[-1] / 1e9):
        raise RuntimeError('Recording did not contain the full commanded motion')
    if args.wbc:
        expected_fsm = 2 if contact else 3  # HOLD for grasping the fixtures, OCS2 for motion.
        if result.get('controller') != 'ocs2_wbc_controller' or result.get('fsm_state') != expected_fsm:
            raise RuntimeError(f'Expected ocs2_wbc_controller in FSM state {expected_fsm}. See tracking.json')
        mode = result.get('mode') or {}
        if not contact and not (mode.get('base_state') == 1 and mode.get('bimanual_state') == 0
                                and mode.get('left_arm_state') == mode.get('right_arm_state') == 1):
            raise RuntimeError(f'Expected WBC with the mobile base unlocked and both arms enabled. Got {mode}')
    if not contact:
        if result['mpc_observations'] <= 0:
            raise RuntimeError('No active OCS2 observations')
        if min(result['base_distance_m'], result['spine_delta_m']) <= .001:
            raise RuntimeError('Base or spine did not move at least 1 mm')
        for side in ['left', 'right']:
            print(side, result[side]['tracking_error_m'], 'm')
            if result[side]['tracking_error_m'] >= .015:
                raise RuntimeError(f'{side} TCP error reached 15 mm')
    print('Passed', folder)


if __name__ == '__main__':
    main()
