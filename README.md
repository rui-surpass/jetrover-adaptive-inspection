# JetRover Adaptive Inspection

<img src="assets/logo.svg" width="58" alt="JetRover Adaptive Inspection logo">

Camera viewpoint planning for local crack inspection inside steel box girders. An operator marks a crack and a nearby flat region in an RGB-D frame. The system estimates target geometry, searches for an imaging pose, checks the arm path and displays a 3D preview before operator-confirmed execution.

## First hardware demonstration

![Camera images before and after the first laboratory adjustment](assets/first-run-comparison.jpg)

[Before camera frame](assets/camera-before.jpg) · [After camera frame](assets/camera-after.jpg) · [Robot before](assets/robot-before.jpg) · [Robot after](assets/robot-after.jpg)

## Run the offline example

Use Python 3.12. Tk is required for the desktop workbench.

```bash
python -m pip install -r requirements-offline.txt
python tools/analyze_recording.py samples/replay/selection.json --assumed-scale 0.001
python inspection_workbench.py --replay samples/replay/selection.json
```

The included capture supports camera-frame inspection. [Hardware deployment](docs/hardware.md) covers ROS 2 Humble, the installed vendor workspace and local commissioning.

## Steel Box Girder — Two-Station Benchmark

<p>
  <img src="assets/sim-high-rviz.jpg" width="48%" alt="High-station RViz view">
  <img src="assets/sim-low-rviz.jpg" width="48%" alt="Low-station RViz view">
</p>

- High station · [RViz video](assets/sim-high.mp4) · [camera output](assets/sim-high-camera.png)
- Low station · [RViz video](assets/sim-low.mp4) · [camera output](assets/sim-low-camera.png)

The real-bridge model benchmark compares damped least squares (DLS), the SVD pseudoinverse (PINV) and trust-region reflective least squares (TRF). The controlled run found a numerical endpoint for all three methods in six cases. The earlier run found endpoints in four cases per method. [Results and protocol](experiments/two-station-ik/README.md) · [Simulation setup](docs/simulation.md) · [Upstream sources](docs/third-party.md)

## Repository layout

- `inspection/` holds geometry, kinematics, capture and motion checks.
- `tools/` and `config/` hold command entry points and runtime settings.
- `scenes/girder/` holds the two-station simulation harness.
- `samples/` holds one RGB-D replay. `experiments/` holds the benchmark records.
- `tests/` holds offline and mocked regression tests.

The hardware images document one successful internal baseline run. The public candidate has offline replay and mocked execution checks. End-to-end runs of this candidate on a physical robot and of the Ubuntu MoveIt mock route are pending.
