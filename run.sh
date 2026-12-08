#!/usr/bin/env bash
# One command: fetch dyna robotics' Taku from MuJoCo Menagerie at a pinned commit, run every stop (taku_stop.py,
# about 20 seconds), and print one result line you can paste back.
# Needs git and python3 with numpy and mujoco (pip install numpy==2.0.2 mujoco==3.3.7 to compare numbers exactly).
# Another interpreter: PYTHON=/path/to/python ./run.sh
set -euo pipefail
cd "$(dirname "$0")"
PY="${PYTHON:-python3}"
"$PY" -c "import numpy, mujoco" 2>/dev/null || {
  echo "run.sh needs numpy and mujoco for $PY: pip install numpy==2.0.2 mujoco==3.3.7" >&2; exit 1; }

M=79a68d43c43bf2a2b281495be4c0fe7759506db2    # google-deepmind/mujoco_menagerie, the commit that added dyna_taku
IN=in-taku
if [ ! -f "$IN/menagerie/dyna_taku/scene.xml" ]; then
  rm -rf "$IN/menagerie"
  git clone --quiet --filter=blob:none --sparse https://github.com/google-deepmind/mujoco_menagerie "$IN/menagerie"
  git -C "$IN/menagerie" sparse-checkout set dyna_taku
  git -C "$IN/menagerie" -c advice.detachedHead=false checkout --quiet "$M"
fi

mkdir -p out
echo "running taku_stop.py (about 20 seconds) ..."
"$PY" taku_stop.py "$IN" out > out/stdout.txt
echo "full printout: out/taku_stop.md (compare with results/2026-11-28-taku_stop.md)"
"$PY" result_line.py out/taku_stop.md results/2026-11-28-taku_stop.md
