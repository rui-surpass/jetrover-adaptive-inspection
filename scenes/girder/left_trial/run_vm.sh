#!/usr/bin/env bash
set -eo pipefail
root="$(cd "$(dirname "$0")/../../.." && pwd)"
cd "$root"
if [[ "${ROS_DISTRO:-}" != humble ]]; then
  printf 'Source ROS 2 Humble and the vendor MoveIt workspace before running this mock simulation.\n' >&2
  exit 2
fi
export ROS_DOMAIN_ID=76 ROS_LOCALHOST_ONLY=1 PYTHONPATH="$root:${PYTHONPATH:-}"
export LEFT_TRIAL_INPUTS="${LEFT_TRIAL_INPUTS:-$root/benchmark-inputs}"
if [[ ! -f "$LEFT_TRIAL_INPUTS/benchmark.json" ]]; then
  printf 'Extract two-station-benchmark-inputs.zip or set LEFT_TRIAL_INPUTS.\n' >&2
  exit 2
fi
if [[ "${1:-}" == --check ]]; then
  python3 - <<'PY'
import json
import os
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
import numpy as np
import rclpy, moveit_msgs, tkinter
from PIL import ImageTk
assets = Path(os.environ['LEFT_TRIAL_INPUTS'])
for suffix in ('', '_low'):
    config = json.loads((assets / f'scene{suffix}.json').read_text(encoding='utf-8'))
    assert config['robot_scale'] == 0.9 and config['alignment_seed_rad']
    with np.load(assets / f'geometry{suffix}.npz', allow_pickle=False) as model:
        for name in ('steel', 'crack'):
            points = model[name]
            assert points.ndim == 3 and points.shape[1:] == (3, 3) and len(points) and np.isfinite(points).all(), name
share = Path(get_package_share_directory('hiwonder_moveit_config'))
for name in ('jetrover.urdf.xacro', 'jetrover.srdf', 'ros2_controllers.yaml'):
    if not (share / 'config' / name).is_file():
        raise FileNotFoundError(share / 'config' / name)
window = tkinter.Tk()
window.withdraw()
window.destroy()
print('PRECHECK PASS: ROS packages, mock model assets, steel/crack mesh and GUI are available.')
PY
  exit
fi
run="${1:-$root/runs/left_trial_vm/$(date +%Y%m%d_%H%M%S)}"
if [[ $# -gt 0 ]]; then shift; fi
mkdir -p "$run"
if [[ -e "$run/result.json" ]]; then
  printf 'Output already contains a result: %s\n' "$run" >&2
  exit 2
fi
run="$(cd "$run" && pwd)"
export LEFT_TRIAL_RUN="$run"
python3 -c 'import numpy, PIL, rclpy, moveit_msgs'
for option in "$@"; do
  if [[ "$option" == trf || "$option" == --ik=trf ]]; then
    if ! python3 -c 'from scipy.optimize import least_squares'; then
      printf 'TRF requires SciPy in the Ubuntu ROS Python environment.\n' >&2
      exit 2
    fi
  fi
done
if [[ "${1:-}" != --auto ]]; then
  python3 -c 'import tkinter; from PIL import ImageTk'
fi
ros2 launch "$root/scenes/girder/left_trial/moveit.launch.py" >"$run/moveit.log" 2>&1 &
planner=$!
trap 'kill -INT "$planner" 2>/dev/null || true; wait "$planner" 2>/dev/null || true' EXIT
printf 'Waiting for MoveIt services\n' | tee "$run/ready.log"
if ! timeout 90 bash -c 'until ros2 service list | grep -qx /check_state_validity; do kill -0 "$1" 2>/dev/null || exit 1; sleep 2; done' _ "$planner" >>"$run/ready.log" 2>&1; then
  tail -n 18 "$run/moveit.log"
  exit 1
fi
python3 -u "$root/scenes/girder/left_trial/sequence.py" "$run" "$@" 2>&1 | tee "$run/sequence.log"
