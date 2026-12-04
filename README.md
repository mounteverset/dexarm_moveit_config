# dexarm_moveit_config

MoveIt 2 Jazzy planning configuration and RViz bringup for the DexArm. The geometry and ROS controller configuration come from `dexarm_description`. The real launch loads the serial hardware plugin from `dexarm_control` through the robot description.

Build from the workspace with `colcon build --packages-up-to dexarm_moveit_config` and source the install overlay. Start the mock arm with:

```bash
ros2 launch dexarm_moveit_config moveit_demo.launch.py
```

For the physical arm, disconnect Rotrics Studio and start read-only bringup:

```bash
ros2 launch dexarm_moveit_config moveit_demo.launch.py hardware:=real port:=/dev/ttyACM0
```

Add `allow_motion:=true` for trajectory execution on the physical arm. Add `rviz:=false` to either mode for headless use.
