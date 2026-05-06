# ThinkGrasp Flask Client

This folder contains a small ROS client for the ThinkGrasp Flask server.

For the two-computer setup, run ThinkGrasp inference on the server computer and
run ROS/camera capture on the local computer.

## Server computer

Start the upload-based Flask server:

```bash
cd /workspace/thinkgrasp/ThinkGrasp
export OPENAI_API_KEY="sk-xxxxx"
python3 realarm_upload_server.py
```

`realarm_upload_server.py` defaults the FGC-GraspNet checkpoint to:

```text
logs/checkpoint_fgc.tar
```

To use another checkpoint, set:

```bash
export THINKGRASP_CHECKPOINT_GRASP_PATH=/path/to/checkpoint.tar
```

Do not use `models/graspnet/logs/log_rs/checkpoint.tar` for this server. That
file belongs to a different GraspNet model layout and will fail with
`Missing key(s)` / `Unexpected key(s)` when loaded as `FGC_graspnet`.

### Regular GraspNet server alternative

If you do not have the FGC-GraspNet checkpoint, run the regular GraspNet upload
server instead:

```bash
cd /workspace/thinkgrasp/ThinkGrasp
export OPENAI_API_KEY="sk-xxxxx"
python3 realarm_graspnet_upload_server.py
```

This server uses:

```text
models/graspnet/logs/log_rs/checkpoint.tar
```

It keeps the same `/grasp_pose` API and response shape, so the local ROS client
command is unchanged.

The server listens on:

```text
http://0.0.0.0:5000/grasp_pose
```

From the local computer, use the server computer's real IP address, for example:

```text
http://147.46.118.233:5000/grasp_pose
```

You can check that Flask is reachable from the local computer with:

```bash
curl http://147.46.118.233:5000/health
```

Expected response:

```json
{"ok": true}
```

## Local computer

Run ROS and the snapshot client from the ROS workspace:

```bash
cd /workspace/ros2_ws
colcon build --symlink-install --packages-select pymoveit2
source install/setup.bash
ros2 run pymoveit2 send_grasp_request.py --ros-args \
  -p instruction:="pick up the banana" \
  -p rgb_topic:=/isaac_rgb \
  -p depth_topic:=/isaac_depth \
  -p server_url:=http://147.46.118.233:5000
```

The node subscribes to:

```text
/isaac_rgb
/isaac_depth
```

Press `g` in the terminal to save the latest RGB/depth frames and instruction
text, then send them to `POST /grasp_pose`.

For the two-computer setup, the local client must upload the files to the
server. Sending only local file paths will not work unless both computers share
the exact same filesystem path.

The upload request uses multipart form fields:

```text
image: RGB PNG file
depth: depth PNG file
text: instruction text file
```

The older same-computer JSON path API looked like this:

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
  -p server_url:=http://147.46.118.233:5000
```

On success, the server response is printed as JSON:

```json
{
  "xyz": [0.0, 0.0, 0.0],
  "rot": [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
  "dep": 0.0
}
```

## Network check only

The `test_server.py` and `test_client_local.py` socket scripts are only for
checking that the two computers can reach each other. The real grasp pipeline
uses the Flask HTTP server on port `5000`, not the raw socket test on port
`5050`.
