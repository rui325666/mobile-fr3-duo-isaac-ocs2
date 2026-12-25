"""Launch WBC, run a checked four-step motion and render the overview video."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

from layout import HERE
from verify import await_line, stop


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, help='New directory. Default is a unique folder in .run')
    args = parser.parse_args()
    ffmpeg = shutil.which(os.getenv('FR3_FFMPEG') or 'ffmpeg')
    if not ffmpeg or 'libx264 ' not in subprocess.check_output(
            [ffmpeg, '-hide_banner', '-encoders'], text=True):
        parser.error('Install ffmpeg with libx264 or set FR3_FFMPEG.')
    python = Path(os.environ.get('FR3_LEROBOT') or HERE/'.deps/lerobot')/'bin/python'
    if not python.is_file():
        parser.error('Install the recording environment first (./install.sh --wbc).')
    directory = args.output_dir
    if directory:
        directory = directory.resolve()
        directory.mkdir(parents=True)
    else:
        directory = Path(tempfile.mkdtemp(prefix='wbc-demo-', dir=HERE/'.run'))
    print('Demo directory', directory)
    run = HERE/'run'
    video, measurements = directory/'raw.mp4', directory/'sequence.json'
    log = directory/'start.log'
    with log.open('w') as stream:
        proc = subprocess.Popen([run, 'start', '--headless', '--no-rgb', '--wbc', '--video', video],
                                start_new_session=True, stdout=stream, stderr=subprocess.STDOUT)
    try:
        await_line(proc, log, 'FR3 ready in OCS2 WBC', 360)
        subprocess.run([run, 'sequence', '--wbc', '--output', measurements], check=True, timeout=600)
    finally:
        stop(proc)
    subprocess.run([python, '-B', HERE/'render_demo.py', video, video.with_suffix('.jsonl'),
                    measurements, directory/'wbc-demo.mp4'], check=True)


if __name__ == '__main__':
    main()
