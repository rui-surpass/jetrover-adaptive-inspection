"""Resolve the Hiwonder planning files from an installed ROS 2 workspace."""

from pathlib import Path


def moveit_resources(share=None):
    if share is None:
        from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

        try:
            share = get_package_share_directory("hiwonder_moveit_config")
        except PackageNotFoundError as exc:
            raise RuntimeError("Source a ROS 2 workspace containing hiwonder_moveit_config.") from exc
    share = Path(share)
    resources = {
        "srdf": share / "config/jetrover.srdf",
        "joint_limits": share / "config/joint_limits.yaml",
        "rviz": share / "rviz/moveit.rviz",
    }
    missing = [str(path) for path in resources.values() if not path.is_file()]
    if missing:
        raise FileNotFoundError("Incomplete Hiwonder MoveIt configuration: " + ", ".join(missing))
    return resources
