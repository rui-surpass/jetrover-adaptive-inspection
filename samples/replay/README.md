# Minimal RGB-D Replay Sample

This sample contains a 640 × 360 RGB frame, raw depth and two stored image regions. It is marked for offline replay.

From the project root, open the capture in the workbench:

```bash
python3 inspection_workbench.py --replay samples/replay/selection.json
```

To reproduce the checked camera-frame geometry without a GUI:

```bash
python3 tools/analyze_recording.py samples/replay/selection.json --assumed-scale 0.001 --out runs/minimal-replay
```

The expected status is `camera_frame_analysis_only`. With the stated depth-scale assumption, the archived verification produced a plane residual of approximately 0.89 mm. This is a replay diagnostic with assumed alignment and scale.
