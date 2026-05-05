# Custom Panda Scripts

This folder is for custom control scripts developed on top of `pymoveit2`.

Build from the ROS workspace:

```bash
cd /workspace/ros2_ws
colcon build --symlink-install --packages-select pymoveit2
source install/setup.bash
```

Start the Panda MoveIt launch first:

```bash
ros2 launch franka_moveit_config moveit.launch.py
```

These scripts default to the group/link names used by that launch:

```text
group_name: panda_arm
base_link_name: panda_link0
end_effector_name: panda_link8
```

Then run a custom script:

```bash
ros2 run pymoveit2 panda_joint_goal.py
```

```bash
ros2 run pymoveit2 panda_pose_goal.py --ros-args \
  -p position:="[0.45, 0.0, 0.35]" \
  -p quat_xyzw:="[1.0, 0.0, 0.0, 0.0]"
```

If you later want to command the hand TCP instead of the flange link, pass matching
MoveIt group/link names with ROS parameters.
