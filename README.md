<h1><img src="assets/girdersight-banner.png" width="100%" alt="GirderSight"></h1>

<img src="assets/jetrover-lab.jpg" width="340" align="right" alt="Tracked JetRover with a green arm, depth camera and gripper on a white background.">

**RGB-D viewpoint planning for steel box girder crack inspection**

The operator marks a crack and a flat patch on the same plate. The workbench reconstructs the target in 3D, searches for a camera pose, and checks the arm path with MoveIt. The operator reviews the motion in 3D before confirming the adjustment and recapture.

项目研究 JetRover 履带式移动机械臂在钢箱梁内部的自适应成像，面向焊接连接处和横隔板开孔边缘的局部裂纹。底盘停稳后，操作者框选裂纹和同一板面上的平整区域。程序根据 RGB-D 估计裂纹位置和板面朝向，搜索相机位姿并检查机械臂路径。确认三维预览后，系统执行调姿、复拍并保存记录。

目前已完成双工位仿真、三种逆运动学方法对比及首次室内实机演示。后续将在相同工况下比较固定姿态、人工调姿和自适应调姿的成像效果、任务成功率与耗时。

<br clear="all">

**[Adaptive adjustment](#camera-views-before-and-after-adaptive-adjustment) · [Workflow](#workflow) · [Imaging metrics](#imaging-metrics) · [Simulation benchmark](#simulation-benchmark) · [Reproduction](#reproduction)**

## Camera views before and after adaptive adjustment

![Camera views of the same crack target before and after adaptive adjustment on the physical JetRover](assets/first-run-comparison.jpg)

Both frames show the same crack target on the lab specimen. After adaptive adjustment, the specimen occupies more of the frame and the crack appears at a larger image scale. Both views use the same viewport crop.

[Camera before](assets/camera-before.jpg) · [Camera after](assets/camera-after.jpg) · [Robot before](assets/robot-before.jpg) · [Robot after](assets/robot-after.jpg)

## Workflow

1. **Capture and select.** Freeze a stationary RGB-D frame. Mark the crack with the red region and a nearby flat patch on the same plate with the blue region. The hardware route checks that the frame has the required camera transform and measured joint feedback.
2. **Reconstruct the target.** Back-project valid depth samples in the blue region using the camera intrinsics. Fit the plate with random sampling and refit its inliers by SVD. Intersect the red-region center and corner rays with the plate and express the resulting points and camera-facing normal in the robot base frame.
3. **Search camera poses.** Use forward kinematics to evaluate candidate joint configurations. For a prescribed working distance, the nominal camera center lies on the target's camera-facing normal and the optical axis points back toward the target. With unrestricted distance, the hardware center-first mode prioritizes framing and reports the resulting working distance.
4. **Check and preview the motion.** Evaluate the modeled collision scene, joint limits and imaging criteria. The hardware route also checks the joint interpolation used by the vendor controller. The preview displays the proposed arm motion, joint changes and estimated duration.
5. **Execute and recapture.** Confirm the preview, recheck the current start and scene, and submit the motion. The hardware route uses measured endpoint feedback and a fresh camera frame. Simulation renders a recapture from the mock controller's readback pose.

| | Ubuntu VM simulation | Physical JetRover |
| --- | --- | --- |
| RGB-D input | Aligned 640 × 480 images rendered from the local girder mesh | Camera frames, intrinsics and timestamped transforms. A bounded trial mode can use nominal vendor parameters |
| Pose search | DLS, PINV or TRF on the common camera residual | DLS by default in both real planning entries. The center-first trial can accept oblique views |
| Motion and feedback | MoveIt/OMPL and a ros2_control mock arm controller. The short chassis approach is TF playback | MoveIt for planning and modeled collision checks. The vendor controller moves the arm and supplies joint readback |
| Result | Numerical endpoint metrics and synthetic recapture, with mock trajectory trials reported separately | Camera recapture and session logs, including motion request and endpoint status |

Both routes share target geometry, camera kinematics and image metrics. Physical execution also depends on local commissioning, live feedback, the camera mount transform and the environment represented in the collision scene.

## Imaging metrics

![Camera center, optical axis, target, plate normal, aim error, incidence angle and working distance](assets/viewpoint-metrics.svg)

<table width="100%">
<thead><tr><th width="222" align="left">Metric</th><th width="405" align="left">Definition</th><th width="212" align="left">VM acceptance</th></tr></thead>
<tbody>
<tr><td><strong>Aim&nbsp;error</strong>&nbsp;(°)</td><td>Angle between the optical axis and the ray from C to P.</td><td>≤ 3°</td></tr>
<tr><td><strong>Incidence&nbsp;angle</strong>&nbsp;(°)</td><td>Angle between the camera-facing plate normal and the ray from P to C.</td><td>Low ≤ 10°<br>High ≤ 60°</td></tr>
<tr><td><strong>Working&nbsp;distance</strong>&nbsp;(mm)</td><td>Straight-line distance from C to P.</td><td>Station-specific window</td></tr>
<tr><td><strong>Image&nbsp;margin</strong>&nbsp;(px)</td><td>Smallest gap between the projected crack ROI and the image edge.</td><td>≥ 15 px</td></tr>
</tbody>
</table>

The original VM demonstration also required aim and incidence to improve by at least 8° and 3°, respectively. The controlled solver suite uses the endpoint criteria in the table. The unrestricted-distance hardware mode checks aim, centering, image margin and a front-facing view, then prefers lower incidence among acceptable poses.

## Simulation benchmark

The scenario uses a real-bridge-derived steel box girder and a 0.9-scale JetRover Tank model. The cracks are synthetic targets placed in the girder geometry.

[![High- and low-station simulation. The top row shows both RViz viewports. The bottom row shows the simulated cracks in matching camera crops.](assets/simulation-stations.jpg)](assets/simulation-stations.jpg)

<table width="100%">
<thead><tr><th width="90" align="left">Station</th><th width="265" align="left">Crack location</th><th width="138" align="right">Size (mm)</th><th width="135" align="right">Approach (mm)</th><th width="211" align="left">Original media</th></tr></thead>
<tbody>
<tr><td>High</td><td>Upper U-rib and diaphragm cutout</td><td align="right">37.87 × 2.00</td><td align="right">250</td><td><a href="assets/sim-high.mp4">Video</a> · <a href="assets/sim-high-rviz.jpg">RViz</a> · <a href="assets/sim-high-camera.png">Camera</a></td></tr>
<tr><td>Low</td><td>Diaphragm seam</td><td align="right">40.63 × 2.00</td><td align="right">230</td><td><a href="assets/sim-low.mp4">Video</a> · <a href="assets/sim-low-rviz.jpg">RViz</a> · <a href="assets/sim-low-camera.png">Camera</a></td></tr>
</tbody>
</table>

### Example VM recaptures

<table width="100%">
<thead><tr><th width="222" align="left">Metric</th><th width="300" align="right">Low station</th><th width="317" align="right">High station</th></tr></thead>
<tbody>
<tr><td><strong>Aim&nbsp;error</strong>&nbsp;(°)</td><td align="right">18.52 → 0.27</td><td align="right">29.27 → 0.92</td></tr>
<tr><td><strong>Incidence&nbsp;angle</strong>&nbsp;(°)</td><td align="right">6.17 → 1.39</td><td align="right">63.97 → 52.88</td></tr>
<tr><td><strong>Working&nbsp;distance</strong>&nbsp;(mm)</td><td align="right">294.4 → 288.4</td><td align="right">405.2 → 509.7</td></tr>
</tbody>
</table>

Values are shown as initial view → recapture. The low station used manual ROI selection for a near-normal view. The high station used automatic ROI selection for a centered oblique view.

### Inverse kinematics comparison

The controlled suite combines the two stations with three starts per station: nominal, a 15 mm retreat, and a 30 mm retreat with a 0.035 rad joint-1 offset. All three solvers use the same camera residual, station settings, 16-start search setting and endpoint criteria. The suite optimizes the common station seeds and excludes direct acceptance of an unoptimized preset.

| Solver | Numerical update and joint limits | Controlled endpoints with visible recapture | Earlier suite | Median controlled search time |
| --- | --- | ---: | ---: | ---: |
| **DLS** · damped least squares | Finite-difference Jacobian, damped normal equations, projected trials and backtracking | 6/6 | 4/6 | 3.37 s |
| **PINV** · SVD pseudoinverse | Finite-difference Jacobian, truncated pseudoinverse, projected trials and backtracking | 6/6 | 4/6 | 2.29 s |
| **TRF** · trust-region reflective | SciPy bounded least squares with a two-point Jacobian and joint bounds passed to the solver | 6/6 | 4/6 | 1.06 s |

TRF had the shortest search time in each of the six controlled cases. All three solvers missed the two perturbed low-station cases in the earlier suite. Timings cover numerical candidate search, including solver-specific Jacobian evaluations and stopping rules. The two-task repeated timing experiment is recorded separately. Batched MoveIt trajectory success and physical runtime remain unmeasured in this comparison.

[Protocol and outcomes](experiments/two-station-ik/README.md) · [36 case–solver records](experiments/two-station-ik/results.csv) · [Repeated timing on two archived tasks](experiments/two-station-ik/archived-task-timing.json)

## Reproduction

| Route | Requirements | Result |
| --- | --- | --- |
| Offline RGB-D replay and tests | Python 3.12. Tk for the optional GUI | Camera-frame reconstruction of the included sample and 37 offline or mocked checks |
| Historical two-station benchmark | Python and local prepared geometry, station settings and camera chain | Six cases per solver and a separate two-task timing run |
| VM mock motion | Ubuntu 22.04, ROS 2 Humble, MoveIt, RViz, Hiwonder overlay and local benchmark inputs | Motion and joint readback through the mock controller |
| Physical robot | Tracked JetRover, Ubuntu 22.04, ROS 2 Humble, vendor workspace and local commissioning | Operator-confirmed adaptive capture and session export |

Run the bundled offline example from the repository root.

```bash
python -m pip install -r requirements-offline.txt
python tools/analyze_recording.py samples/replay/selection.json --assumed-scale 0.001
python -m unittest discover -s tests -v
```

To open the recorded frame in the desktop workbench, use `python inspection_workbench.py --replay samples/replay/selection.json`. Offline reconstruction uses the declared depth scale and stays in the camera frame.

[Hardware deployment](docs/hardware.md) · [Simulation commands and input format](docs/simulation.md) · [Bridge model and vendor configuration sources](docs/third-party.md)

## Repository map

| Path | Contents |
| --- | --- |
| `inspection/` | Target geometry, kinematics, imaging metrics, feedback and execution checks |
| `tools/`, `config/` | Entry points, vendor integration and runtime settings |
| `scenes/girder/left_trial/` | High- and low-station virtual camera and mock motion harness |
| `samples/replay/` | Minimal RGB-D recording for offline use |
| `experiments/two-station-ik/` | Trial protocol, historical results and timings |
| `tests/`, `.github/workflows/` | Offline and mocked regression checks |

The first hardware demonstration used the internal laboratory baseline. The GitHub candidate has passed the offline checks and the historical numerical benchmark has been rerun with its local inputs. End-to-end Ubuntu MoveIt mock and physical robot runs of the GitHub candidate are pending.
