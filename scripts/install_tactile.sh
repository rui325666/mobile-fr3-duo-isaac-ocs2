#!/usr/bin/env bash
# Optional, project-local TacEx optical backend for Isaac Sim 5.1 standalone.
set -euo pipefail
root="$(cd -- "$(dirname -- "$0")/.." && pwd)"
sim="${FR3_ISAAC:-$HOME/isaac-sim-standalone-5.1.0}"
python="$sim/kit/python/bin/python3"
deps="$root/.deps"
if [[ ! -x "$python" ]]; then
    echo "Set FR3_ISAAC to an Isaac Sim 5.1 standalone installation (missing $python)." >&2
    exit 1
fi
export CUDA_VISIBLE_DEVICES="" OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export PYTHONDONTWRITEBYTECODE=1
unset PYTHONPATH PYTHONHOME LD_LIBRARY_PATH
"$python" -I -B - "$sim" <<'PY'
import platform, sys
from pathlib import Path
ml = Path(sys.argv[1]) / 'exts/omni.isaac.ml_archive/pip_prebundle'
if (sys.platform, platform.machine(), sys.version_info[:2]) != ('linux', 'x86_64', (3, 11)):
    raise SystemExit('Expected Linux x86_64 and Isaac Sim Python 3.11.')
if not (ml / 'torch-2.7.0+cu128.dist-info').is_dir():
    raise SystemExit(f'Expected Isaac Sim 5.1 PyTorch 2.7.0+cu128 in {ml}')
PY

# Check each download before exposing Python modules or loading calibration files.
fetch() {
    local url="$1" path="$2" expected="$3"
    if [[ -f "$path" ]] && echo "$expected  $path" | sha256sum --check --status; then
        return
    fi
    mkdir -p -- "$(dirname -- "$path")"
    echo "Downloading ${path#"$deps/"}"
    curl --proto '=https' --proto-redir '=https' -fLsS --retry 3 --connect-timeout 20 \
        --max-time 240 --output "$path.part" "$url"
    echo "$expected  $path.part" | sha256sum --check --status || {
        echo "SHA-256 mismatch for $url" >&2
        exit 1
    }
    mv -- "$path.part" "$path"
}

if [[ -z "${TACEX_ROOT:-}" ]]; then
    ref=f2051944e469a961241271fbf6fb60e272fc336b
    raw="https://raw.githubusercontent.com/DH-Ng/TacEx/$ref"
    code=source/tacex/tacex/simulation_approaches/gpu_taxim/sim
    calib=source/tacex_assets/tacex_assets/data/Sensors/GelSight_Mini/calibs/taxim/640x480
    while read -r digest file; do
        fetch "$raw/$file" "$deps/TacEx/$file" "$digest"
    done <<FILES
a8e3823551e9586dcaa243d33dbb670529bef0b08150d0a6c4d8f6e8134def56 $code/LICENSE
4bbdf5ad6cc5d34a220a830d08b6953a5bdb165b2ac2d4fae0ca8e9912557512 $code/__init__.py
2616beee50e91993b83c17de68062482a9e2aa46b42ba0d75138a0c40fcdd044 $code/calibration.py
a6c2ac72e870d39aaa322830c1f36842f41188818e34e8fe809f22c65279d218 $code/taxim.py
a2468a7bf84917b5d5ef34dafc6fd11b2780f2e6394ede5954103be82e6ab583 $code/taxim_impl.py
ca5d3c753f905a9fe7e878b305f685f345be8d3a049058c292a5e40649a08442 $code/taxim_torch.py
466a5c049fd24db28d8196c883734b4306ae762b6708b8d07fe29fe9eae179b7 $calib/params.json
410054cb740feea28d73924eba71f057e709cc801ab800e62d3f80f019f1a31b $calib/gelmap.npy
596341551a4eb3927b19d14bc1a3fe5e5ff5ac95207b8064c090442e1e294b56 $calib/polycalib.npz
6816caae94dfc05ab2f6001914e51a30d89ce050dff2e726c2456e0636304e32 $calib/shadowTable.npz
a728d126e6c6bea277ad2511c459af2f684829143be9d9d9cfce49932a169bc1 $calib/dataPack.npz
FILES
else
    echo "Using existing trusted TACEX_ROOT=$TACEX_ROOT (no TacEx download or modification)"
fi

wheel=torch_scatter-2.1.2+pt27cu128-cp311-cp311-linux_x86_64.whl
fetch "https://data.pyg.org/whl/torch-2.7.0%2Bcu128/${wheel/+/%2B}" "$deps/wheels/$wheel" \
    988f0a856d7f45ea6b0ee6c7ccd95d359001c50cb50bd50a03ab21d3f48f6383
"$python" -I -B -m pip --isolated --disable-pip-version-check install \
    --no-deps --no-index --no-cache-dir --no-compile --upgrade \
    --target "$deps/torch-scatter" "$deps/wheels/$wheel"

# Exercise the same imports, calibration loading and tensor shapes as tactile.py,
# without launching Kit, rendering the robot, or requiring a free GPU.
"$python" -I -B - "$root" "$sim" <<'PY'
import sys
from pathlib import Path
root, sim = map(Path, sys.argv[1:])
sys.path.insert(0, str(root))
sys.path.extend(str(p) for p in (sim / "extscache").glob("omni.kit.pip_archive-*/pip_prebundle"))
sys.path.append(str(sim / "exts/omni.isaac.ml_archive/pip_prebundle"))
from tactile import _taxim
import torch
model = _taxim()
heights = torch.zeros((4, 120, 160))
result = model.render_direct(heights, with_shadow=False, press_depth=-heights.amin((1, 2)))
if tuple(result.shape) != (4, 3, 120, 160) or not torch.isfinite(result).all():
    raise SystemExit("Taxim optical backend failed the four-image CPU test")
print("Taxim CPU check passed: four 160x120 RGB images (no contact).")
PY
