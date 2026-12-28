#!/usr/bin/env bash
# Builds phase2_multisensor/.venv-hessian (experiments H and T, DECISIONS 2026-11-14 / 2026-11-27):
# KISS-ICP v1.3.0 from source + third_party/kiss_icp_hessian patch, KISS-SLAM 0.0.2 wheel + the
# files in third_party/kiss_slam_hessian. The pipx environments are not touched.
#   KISS_ICP_HESSIAN=0   switch the Hessian computation off (timing conditions I and W)
#   KS_ODOM_INFO=hessian ICP-Hessian on odometry factors (condition H)
#   KS_TIMING=<file>     per-event timing, written as .jsonl at the end of the run
set -euo pipefail
cd "$(dirname "$0")/.."
REPO=$(cd .. && pwd); SRC=${SRC:-$HOME/src}; VENV=.venv-hessian; PY=$VENV/bin/python
mkdir -p "$SRC"
[ -d "$SRC/kiss-icp-hessian" ] || git clone -q --depth 1 --branch v1.3.0 https://github.com/PRBonn/kiss-icp.git "$SRC/kiss-icp-hessian"
git -C "$SRC/kiss-icp-hessian" checkout -q -- . && git -C "$SRC/kiss-icp-hessian" apply "$REPO/third_party/kiss_icp_hessian/kiss-icp-v1.3.0-hessian.patch"
[ -x $PY ] || uv venv --python 3.12.15 $VENV
uv pip install --python $PY -r "$REPO/third_party/kiss_slam_hessian/requirements-hessian.txt"
uv pip install --python $PY --no-deps map_closures==2.2.0 kiss-slam==0.0.2
echo "scikit-build-core==0.12.2" > "$SRC/build-constraints.txt"
uv pip install --python $PY --no-deps --reinstall --no-cache --build-constraint "$SRC/build-constraints.txt" "$SRC/kiss-icp-hessian/python"
SITE=$($PY -c "import kiss_slam, os; print(os.path.dirname(kiss_slam.__file__))")
cp "$REPO"/third_party/kiss_slam_hessian/{slam.py,pipeline.py,hessian_info.py} "$SITE/"
# experiment K stage timers (KS_STAGES, off unless set; DECISIONS 2026-12-27)
cp "$REPO"/third_party/kiss_icp_hessian/kiss_icp.py "$($PY -c "import kiss_icp, os; print(os.path.dirname(kiss_icp.__file__))")/kiss_icp.py"
echo "built: $($PY -c 'import kiss_icp, kiss_slam; print(kiss_icp.__file__, kiss_slam.__file__)')"
