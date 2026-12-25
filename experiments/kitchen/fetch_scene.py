"""Install or verify the kitchen scene from Mobile-Bimanual-Manipulation v2.1."""
import argparse
import hashlib
import json
import shutil
import sys
import tempfile
import urllib.request
import zipfile
from pathlib import Path


DEST = Path(__file__).resolve().parents[2] / '.deps' / 'kitchen-v2.1'
RELEASE = 'FR3-Duo-Runtime-v2.1'
URL = ('https://github.com/rui325666/Mobile-Bimanual-Manipulation/releases/'
       'download/v2.1.0/' + RELEASE + '.zip')
ZIP_BYTES = 883098678
ZIP_SHA = '3f423f541df9185ad05013a537f8089a45596d5a183b2bb8471da68f7a8bf239'
MANIFEST_SHA = 'fa4df5fd7195cd3584d9f4a19031c07258e4273be7f3ce2ace716b00a1644b3d'
PREFIX = RELEASE + '/isaaclab_fr3_duo/assets/'
BLOCK = 1024 * 1024


def check_hash(path, expected):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(BLOCK), b''):
            digest.update(chunk)
    if digest.hexdigest() != expected:
        raise ValueError(f'SHA-256 mismatch: {path}')


def manifest(directory):
    path = directory / 'manifest.json'
    if path.is_symlink() or not path.is_file():
        raise ValueError(f'Expected a regular file: {path}')
    check_hash(path, MANIFEST_SHA)
    data = json.loads(path.read_text(encoding='utf-8'))
    names = data['scenes']['kitchen']
    if len(set(names)) != 94 or 'kitchen.usda' not in names:
        raise ValueError('Unexpected kitchen manifest')
    for name in names:
        if '\\' in name or Path(name).is_absolute() or '..' in Path(name).parts:
            raise ValueError(f'Unsafe scene path: {name}')
    return {name: data['sha256'][name] for name in names}


def verify(directory):
    if directory.is_symlink() or not directory.is_dir():
        raise ValueError(f'Expected an asset directory: {directory}')
    for name, expected in manifest(directory).items():
        path = directory
        for part in Path(name).parts:
            path = path / part
            if path.is_symlink():
                raise ValueError(f'Unexpected symlink: {path}')
        if not path.is_file():
            raise ValueError(f'Missing scene file: {path}')
        check_hash(path, expected)


def extract(archive, directory):
    if archive.stat().st_size != ZIP_BYTES:
        raise ValueError(f'Expected the {ZIP_BYTES}-byte v2.1 runtime ZIP: {archive}')
    check_hash(archive, ZIP_SHA)
    directory.mkdir()
    with zipfile.ZipFile(archive) as source:
        def copy(name):
            path = directory / name
            path.parent.mkdir(parents=True, exist_ok=True)
            with source.open(PREFIX + name) as src, path.open('xb') as dst:
                shutil.copyfileobj(src, dst, BLOCK)

        # Only materialize regular files from the pinned list, ignoring ZIP paths
        # outside the scene and never restoring symlinks or executable attributes.
        copy('manifest.json')
        for name in manifest(directory):
            copy(name)
    verify(directory)


def install(archive):
    if DEST.exists() or DEST.is_symlink():
        verify(DEST)
        return
    DEST.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=DEST.parent, prefix='.kitchen-') as tmp:
        if archive is None:
            archive = Path(tmp) / (RELEASE + '.zip')
            print(f'Downloading {URL}', flush=True)
            with urllib.request.urlopen(URL, timeout=90) as src, archive.open('xb') as dst:
                shutil.copyfileobj(src, dst, BLOCK)
        staged = Path(tmp) / 'scene'
        extract(archive, staged)
        if DEST.exists() or DEST.is_symlink():
            raise FileExistsError(DEST)
        staged.rename(DEST)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    inputs = parser.add_mutually_exclusive_group()
    inputs.add_argument('--archive', type=Path, help='Install from a local v2.1 runtime ZIP')
    inputs.add_argument('--check', type=Path, metavar='ASSETS', help='Only verify an existing assets directory')
    args = parser.parse_args()
    try:
        if args.check is not None:
            verify(args.check)
        else:
            install(args.archive)
    except (OSError, ValueError, KeyError, zipfile.BadZipFile) as exc:
        sys.exit(f'Kitchen scene error: {exc}')
    print(f'Kitchen v2.1 verified (94 files): {(args.check or DEST) / "kitchen.usda"}')
