"""Download the unmodified Franka asset and install it under the checkout."""
import argparse
import hashlib
import subprocess
import sys
import tarfile
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MODEL = 'mobile_fr3_duo_with_vision_and_manipulation_kit'
NAME = MODEL + '-isaacsim6.tar.gz'
URL = 'https://github.com/frankarobotics/franka_simulation/releases/download/v0.1.0/' + NAME
API_URL = 'https://api.github.com/repos/frankarobotics/franka_simulation/releases/assets/511543390'
SHA256 = '26b3543fe23085304f20188196dcde67d13e90f779adf2b2428f89637e54ffb8'


def check(path, digest):
    with path.open('rb') as stream:
        if hashlib.file_digest(stream, 'sha256').hexdigest() != digest:
            raise ValueError(f'SHA-256 mismatch: {path}. Move the old file aside and retry.')


def verify(directory, manifest):
    for line in manifest.decode().splitlines():
        digest, name = line.split(maxsplit=1)
        name = name.removeprefix('*')
        path = directory / name
        if not path.resolve().is_relative_to(directory.resolve()):
            raise ValueError(f'Unexpected path: {name}')
        check(path, digest)
    for name in ['worlds/sensor_test_world.usda', 'sensors/franka_vision_and_manipulation_kit.json',
                 MODEL + '.usda']:
        if not (directory / name).is_file():
            raise FileNotFoundError(name)


def install(archive=None, dest=ROOT/'assets'):
    dest.mkdir(parents=True, exist_ok=True)
    target = dest / MODEL
    source = archive if archive is not None else dest / NAME
    with tempfile.TemporaryDirectory(dir=dest) as work:
        if archive is None and not source.exists():
            part = Path(work) / NAME
            fetch = ['curl', '-fLsS', '--retry', '2', '--connect-timeout', '20',
                     '--max-time', '300', '--proto', '=https', '--proto-redir', '=https',
                     '-H', 'Accept: application/octet-stream', '-o', str(part)]
            for url in (URL, API_URL):
                try:
                    subprocess.run([*fetch, url], check=True)
                    check(part, SHA256)
                    break
                except (subprocess.CalledProcessError, ValueError):
                    if url == API_URL:
                        raise
                    print('Retrying the same release via the GitHub assets API.', file=sys.stderr)
            part.rename(source)
        check(source, SHA256)
        with tarfile.open(source, 'r:gz') as tf:
            manifest = tf.extractfile(MODEL + '/SHA256SUMS').read()
            if target.exists():
                verify(target, manifest)
            else:
                if any(not (m.isfile() or m.isdir()) or Path(m.name).parts[0] != MODEL for m in tf):
                    raise ValueError('Unexpected package layout')
                tf.extractall(work, filter='data')
                verify(Path(work) / MODEL, manifest)
                (Path(work) / MODEL).rename(target)
    print(f'Franka v0.1.0 verified: {target}')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--archive', type=Path, help='Use the original release archive offline')
    args = parser.parse_args()
    try:
        install(args.archive)
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        sys.exit(str(exc))
