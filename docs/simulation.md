# Simulation and Reproduction

## Offline checks with the repository

```bash
python -m pip install -r requirements-offline.txt
python -m unittest discover -s tests -v
```

The suite uses an original synthetic kinematic fixture to check all three solvers. Other checks exercise camera geometry, feedback, job diagnostics and mocked physical planning. This route runs without the bridge mesh or a ROS installation.

## Historical bridge benchmark

Use the original locally prepared benchmark inputs if available. The raw and derived model geometry follows the terms described in [upstream sources](third-party.md). The model listing supplies the source geometry. It does not supply the project's authored scene, camera poses or two prepared stations.

The input directory needs `benchmark.json` with `search_starts`, `scene.json` and `scene_low.json` with station settings, the expanded `camera_chain.urdf`, and `geometry.npz` and `geometry_low.npz` with `steel` and `crack` triangle arrays of shape `(N, 3, 3)`. For the archived-task timing command, include the corresponding `archived-tasks/{low,high}/before/{task,capture}.json` and `archived-tasks/low/result.json`.

```bash
python tools/run_girder_ik_cases.py --inputs /path/to/benchmark-inputs outputs/ik-cases
python tools/compare_girder_ik.py --inputs /path/to/benchmark-inputs --output outputs/timing.json
```

The first command writes 18 case–solver outcomes and synthetic recaptures. The second compares timings on two previously recorded tasks. Timings vary with the host. See the [historical records](../experiments/two-station-ik/README.md).

## Optional MoveIt mock route

Use Ubuntu 22.04, ROS 2 Humble, MoveIt, RViz, the installed Hiwonder overlay, and the prepared benchmark inputs. Use ROS-compatible NumPy, Pillow, Tk, PyYAML and SciPy. Launch the mock route in a ROS environment isolated from the physical robot.

```bash
export LEFT_TRIAL_INPUTS=/path/to/benchmark-inputs
bash scenes/girder/left_trial/run_vm.sh --check
bash scenes/girder/left_trial/run_vm.sh outputs/mock-high --auto --station high --ik dls
bash scenes/girder/left_trial/run_vm.sh outputs/mock-low --auto --station low --ik trf
```

This entry point checks that the vendor description selects mock hardware and keeps ROS traffic on localhost. Use new output directories. The candidate's Ubuntu mock run remains pending.
