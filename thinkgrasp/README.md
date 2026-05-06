# ThinkGrasp Flask Client

This folder contains a small client for `thinkgrasp/ThinkGrasp/realarm.py`.
Start the Flask server first:

```bash
cd /workspace/thinkgrasp/ThinkGrasp
python3 realarm.py
```

Then start the ROS snapshot client from the ROS workspace:

```bash
cd /workspace/ros2_ws
colcon build --symlink-install --packages-select pymoveit2
source install/setup.bash
ros2 run pymoveit2 send_grasp_request.py --ros-args -p instruction:="pick up the banana"
```

The node subscribes to:

```text
/isaac_rgb
/isaac_depth
```

Press `g` in the terminal to save the latest RGB/depth frames and instruction
text, then send this JSON body to `POST /grasp_pose`:

```json
{
  "image_path": "/tmp/thinkgrasp/rgb_YYYYMMDD_HHMMSS.png",
  "depth_path": "/tmp/thinkgrasp/depth_YYYYMMDD_HHMMSS.png",
  "text_path": "/tmp/thinkgrasp/instruction_YYYYMMDD_HHMMSS.txt"
}
```

Press `q` to quit.

Useful parameters:

```bash
ros2 run pymoveit2 send_grasp_request.py --ros-args \
  -p instruction:="pick up the red cup" \
  -p rgb_topic:=/isaac_rgb \
  -p depth_topic:=/isaac_depth \
  -p output_dir:=/tmp/thinkgrasp \
  -p server_url:=http://127.0.0.1:5000
```

On success, the server response is printed as JSON:

```json
{
  "xyz": [0.0, 0.0, 0.0],
  "rot": [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
  "dep": 0.0
}
```
