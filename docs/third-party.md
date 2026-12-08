# Upstream Sources

## Bridge model

The high- and low-station benchmark uses an online bridge model as the basis of its steel geometry. The project identifies the source as [the 3D66 model listing](https://3d.3d66.com/relation/xlZ85D.html). The local Blender exporter identifies the base object as `Obj3d66-8544349-2-688`. The listing could not be fetched during release review, so the listing title and creator are unverified.

The [3D66 platform terms](https://service.3d66.com/rule/6.html) describe the permissions required to redistribute downloaded model files. Obtain the model through its original source under the applicable terms. The repository includes experiment results and rendered examples. The original model, Blender working files, texture files and exported triangle arrays are external inputs.

## JetRover MoveIt configuration

The reference is Hiwonder's `hiwonder_moveit_config.zip` from the **MoveIt and Gazebo Simulation → Virtual Machine Configuration and Package Import → Feature Package Files** tutorial materials for JetRover Orin NX (2025). See [Hiwonder's package import instructions](https://wiki.hiwonder.com/projects/JetRover/en/jetrover-jetson-nano/docs/8.MoveIt_Gazebo_Simulation.html) and [vendor resources](https://wiki.hiwonder.com/projects/JetRover/en/jetrover-jetson-nano/docs/resources_download.html).

- Package name and version are `hiwonder_moveit_config` and `0.3.0`.
- The reference archive SHA-256 is `f44fad1b05ecab945edab777e9cac3410505a3e993da30e8133877c6bda0abf3`.
- The package manifest declares BSD. The source ZIP contains no standalone license notice. This repository resolves the original SRDF, joint limits and RViz configuration from the installed vendor workspace. The project supplies its OMPL settings and applies its fixed track-base semantic adjustment at runtime.

The hardware route also uses the installed vendor description, camera and controller packages. The simulation route uses the vendor's mock hardware configuration and the local benchmark inputs described in the [simulation guide](simulation.md).
