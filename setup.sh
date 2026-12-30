#!/usr/bin/env bash
# Get the public G1 model and the retargeted clip, then build the simulator.
set -euo pipefail
cd "$(dirname "$0")"
PYTHON=${PYTHON:-python3}
MOTION=${1:-dance1_subject3}
MODEL_COMMIT=1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d
DATA_COMMIT=ce1572906efe6157840e8474d5a0d7aa87481e74

if [ ! -d external/unitree_mujoco ]; then
  git clone --filter=blob:none --no-checkout https://github.com/unitreerobotics/unitree_mujoco external/unitree_mujoco
  git -C external/unitree_mujoco sparse-checkout set unitree_robots/g1
  git -C external/unitree_mujoco checkout -q "$MODEL_COMMIT"
fi

CLIP=$("$PYTHON" -c "import json,sys; print(json.load(open('config/motions.json'))[sys.argv[1]]['clip'])" "$MOTION")
mkdir -p data/lafan1_g1
if [ ! -f "data/lafan1_g1/$CLIP.csv" ]; then
  curl -fL --retry 3 -o "data/lafan1_g1/$CLIP.csv.part" \
    "https://huggingface.co/datasets/lvhaidong/LAFAN1_Retargeting_Dataset/resolve/$DATA_COMMIT/g1/$CLIP.csv"
  mv "data/lafan1_g1/$CLIP.csv.part" "data/lafan1_g1/$CLIP.csv"
fi

make PYTHON="$PYTHON"
"$PYTHON" tools/make_reference.py "$MOTION"
