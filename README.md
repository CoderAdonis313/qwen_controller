# Qwen Robot Controller

ROS 2 Jazzy package that combines a camera image, Vicon robot poses,
and natural-language instructions to generate and execute waypoint plans.

## How it works

1. `pose_grab_node` reads Vicon transforms and publishes fresh robot
   positions and headings on `/qwen/pose_snapshot` at 10 Hz.
2. `cam_node` captures and undistorts camera frames. It provides a
   base64 JPEG through `/qwen/get_image` and records video with
   instruction/response text.
3. `qwen_client_node` accepts terminal instructions and sends the latest
   image, robot poses, arena bounds, and recent conversation to a
   vLLM OpenAI-compatible API.
4. The model returns a JSON response containing optional robot waypoints.
   The client validates and stores the plan.
5. Typing `execute` publishes the stored plan to `/qwen/validated_plan`.
   `controller_node` follows the waypoints using pose feedback and
   publishes velocity commands.

Robots execute simultaneously; each robot follows its waypoints in order.
Scene questions return a text answer without a motion plan.

## Requirements

- ROS 2 Jazzy with this workspace built.
- Python OpenCV, NumPy, and SciPy.
- A compatible camera and matching calibration file.
- Running Vicon and robot bringup systems.
- A GPU server running vLLM with a supported vision-language model.
- ROS connectivity between machines and synchronized clocks for pose timestamps.

## Configuration

Create `.env` in the package directory:

```bash
QWEN_HOST=<inference-server-ip>
QWEN_PORT=8000
QWEN_MODEL=Qwen/Qwen3-VL-4B-Thinking-FP8
QWEN_API_KEY=<shared-server-token>
```

The server and client must use matching model names and API tokens.
The token is configured by you; this package does not generate it.

- `config/arena.json`: waypoint bounds in meters, currently
  `0.5 <= x,y <= 2.5`.
- `launch/demo.launch.py`: four robots, `SS_TB3_1`–`SS_TB3_4`,
  with Vicon topics `/vicon/SS_TB3_N/SS_TB3_N` and velocity topics
  `/TBN/cmd_vel`.
- `launch/cam.launch.py`: camera index, calibration file, frame rate,
  and recording location.

Arena bounds and robot poses must use the same coordinate frame.
The package currently uses Vicon coordinates directly.

## Build and run

Build from the workspace:

```bash
cd ~/dev/ros2_codes/research_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select qwen_controller --symlink-install
```

Start Vicon and robot bringup separately. Then run these commands in
separate terminals from the package directory:

```bash
# GPU server, with its vLLM environment active
bash scripts/server_run.bash

# ROS machine receiving Vicon poses and controlling robots
bash scripts/controller_run.bash

# Machine connected to the camera
bash scripts/cam_run.bash

# Interactive client
bash scripts/client_run.bash
```

The ROS helper scripts assume the workspace path shown above.
The camera runs separately because it is disabled in `demo.launch.py`.
Camera recordings are saved under `~/qwen_demo_videos/`.

## Usage

At the client prompt:

```text
instruction> Describe the arena.
instruction> Move SS_TB3_1 to x=1.5, y=1.5.
instruction> execute
instruction> reset
```

`execute` sends the stored plan. `reset` clears conversation history and
the stored plan; it does not stop robots already moving.
A new instruction replaces any previously stored plan.

To cancel active motion, run in a sourced ROS terminal:

```bash
ros2 topic pub --once /qwen/cancel std_msgs/msg/Empty '{}'
```

## Current limitations

Plans are checked for valid robot names, finite coordinates, and arena
bounds. The controller stops when tracking becomes stale and uses an
8 cm waypoint tolerance.

Obstacle avoidance, robot-to-robot collision checking, and camera-to-arena
coordinate mapping are not implemented. Review proposed paths before
execution. The current implementation connects to vLLM; Gemini support
would require a client adapter.