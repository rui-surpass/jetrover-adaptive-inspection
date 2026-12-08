# JetRover Hardware Deployment

**Candidate release** · `v0.1.0-lab-hardware` (public source candidate)

This package runs the adaptive imaging workbench on a tracked JetRover with a Dabai RGB-D camera. The workbench currently uses Chinese labels. This guide gives the corresponding control positions and English names.

## 1. Check the controller environment

Use the JetRover desktop and its vendor ROS 2 terminal on Ubuntu 22.04 with ROS 2 Humble. Install MoveIt 2 and the system Python dependencies for ROS, OpenCV message conversion, Tk, NumPy, Pillow and PyYAML. Keep the vendor workspace sourced. Confirm these packages resolve from that terminal:

```bash
for package in hiwonder_moveit_config peripherals jetrover_description ros_robot_controller robot_state_publisher moveit_ros_move_group moveit_msgs moveit_planners_ompl; do
  ros2 pkg prefix "$package" || break
done
python3 -c 'import rclpy, cv_bridge, message_filters, tf2_ros, tkinter, numpy, yaml; from PIL import ImageTk'
printenv ROS_VERSION ROS_DISTRO MACHINE_TYPE LIDAR_TYPE DEPTH_CAMERA_TYPE need_compile
```

The vendor environment must expose `/dev/rrc`, set `DEPTH_CAMERA_TYPE=Dabai` and define `need_compile` as `True` or `False`. Use the vendor values for the other model settings. The driver, SDK, camera launch files, robot description, meshes and MoveIt semantics come from the installed vendor workspace. See [upstream sources](third-party.md) for the verified tutorial archive and required configuration files. Check that the mapping in `config/robot.json` matches the local robot before commanding motion. It is a reference mapping for the tracked configuration.

## 2. Extract and start

Extract the complete source ZIP to a new directory or check out the release tag. From the project root, optionally run the read-only inventory, then start the managed session:

```bash
bash start.sh doctor
bash start.sh real-test
```

Close any vendor arm application, other camera streams and earlier test windows before starting. If prompted by the launcher, enter the local sudo password in the terminal to temporarily stop the vendor services that own the devices. The launcher checks dependencies, device ownership, measured joint reads and RGB-D capture before opening the workbench. Startup itself requests no arm motion. On failure, use the stage and log path printed in the terminal.

## 3. Commission the local robot

On a first installation, arrange a clear motion area and verify that the physical stop method is accessible. Open **Manual Adjustment** using the second button in the left panel. Read the joint positions from the toolbar. For each joint the workbench lists as missing, check the mapping and motion direction using **Confirm Adjustment** below the joint table, then use **Diagnostics** in the manual toolbar to open **Stop Test**. Review each joint, direction, target and duration before confirming.

Collect an angle record and a stop record for each joint that the planned motion uses. A stop record needs measured movement before the stop request and a stable endpoint before the original target. The workbench saves qualified records locally, keyed to the controller host, vendor driver, SDK and joint configuration. Recheck the physical setup and recommission if the robot, servo assignment or zero positions change.

## 4. Plan, preview and capture

1. Return to the main window. Click **Prepare Devices** at the top left. Wait for planning, joint feedback and camera time synchronization to be ready.
2. With the arm stationary, click **Freeze Frame**, the third button on the left. Draw the red box over the crack. Select the blue box control and mark adjacent flat material on the same plate.
3. Click **Calculate and Plan** at the top right. Review the joint changes, estimated duration and predicted camera alignment. Open **3D Preview** directly below it and inspect the arm motion.
4. With the area clear and the displayed plan current, click **Confirm Execution**, the third button on the right. Keep the physical stop available. A failed check reports the stage and whether motion was requested. Inspect the robot state before continuing after a motion fault.
5. Check the post-motion camera view and click **Save Record**. Close the workbench normally. After cleanup, the terminal prints the session ZIP path under `runs/sessions/`. Keep that ZIP with the experiment notes. If automatic export reports an error, retain the session folder and consult its `export_error.txt`.

The launcher leaves any vendor services it stopped inactive at exit. Resume normal vendor operation using the controller's standard procedure after the managed session ends.

## Offline replay

```bash
bash start.sh replay
python3 tools/analyze_recording.py samples/replay/selection.json --assumed-scale 0.001 --out runs/minimal-replay
```

The sample reproduces camera-frame geometry with assumed depth scale. Physical execution requires a new synchronized capture from the local device. For the bridge simulation, see the [simulation guide](simulation.md).
