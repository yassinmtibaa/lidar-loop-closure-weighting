#!/usr/bin/env bash
# Builds phase2_multisensor/.venv-counters (NCLT vs KITTI workload counters, DECISIONS 2026-12-23):
# the .venv-hessian build (KISS-ICP v1.3.0 + Hessian patch, KISS-SLAM 0.0.2 + third_party/kiss_slam_hessian)
# plus per-scan workload counters (third_party/kiss_icp_counters). Not used for timing: counting costs time.
#   KS_COUNTERS=<file>   one JSON line per register_frame call (points, ICP iterations, neighbours searched, ...)
# .venv-hessian (the timing build) is not touched.
set -euo pipefail
cd "$(dirname "$0")/.."
REPO=$(cd .. && pwd); SRC=${SRC:-$HOME/src}; VENV=.venv-counters; PY=$VENV/bin/python
mkdir -p "$SRC"
[ -d "$SRC/kiss-icp-counters" ] || git clone -q --depth 1 --branch v1.3.0 https://github.com/PRBonn/kiss-icp.git "$SRC/kiss-icp-counters"
git -C "$SRC/kiss-icp-counters" checkout -q -- . && git -C "$SRC/kiss-icp-counters" apply "$REPO/third_party/kiss_icp_counters/kiss-icp-v1.3.0-hessian-counters.patch"
[ -x $PY ] || uv venv --python 3.12.15 $VENV
uv pip install --python $PY -r "$REPO/third_party/kiss_slam_hessian/requirements-hessian.txt"
uv pip install --python $PY --no-deps map_closures==2.2.0 kiss-slam==0.0.2
echo "scikit-build-core==0.12.2" > "$SRC/build-constraints.txt"
uv pip install --python $PY --no-deps --reinstall --no-cache --build-constraint "$SRC/build-constraints.txt" "$SRC/kiss-icp-counters/python"
SITE=$($PY -c "import kiss_slam, os; print(os.path.dirname(kiss_slam.__file__))")
cp "$REPO"/third_party/kiss_slam_hessian/{slam.py,pipeline.py,hessian_info.py} "$SITE/"
echo "built: $($PY -c 'import kiss_icp, kiss_slam; print(kiss_icp.__file__, kiss_slam.__file__)')"
