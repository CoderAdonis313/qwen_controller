# Qwen + MegaPose TurtleBot demo

Type a task, let the existing Qwen server propose arena-frame waypoints, and
execute them using your existing MegaPose relative-pose topics. All additions
live in this repository; `mpose_rt` and `mpose_live` source code is unchanged.
The original camera scripts and `qwen_run.bash` are preserved.

This first demo moves **one robot at a time**. Qwen selects robots/waypoints;
a 20 Hz proportional controller generates `Twist` commands. There is no image
capture in this client: MegaPose already supplies the geometry. Qwen runs in a
background thread so inference cannot block pose processing or operator stop.

## Existing interfaces

These defaults were checked against `mpose_rt` branch `rt-demo-multi` and
`mpose_live` branch `master` on November 11, 2026.

| Purpose | Topic / type |
| --- | --- |
| Relative pose | `/relative_pose/estimated/botN_marker/botN_marker`, `geometry_msgs/msg/TransformStamped` |
| Pose parent / child | `arena1_marker` / `botN_marker` |
| Raw tracking validity/reset | `/mpose/packets`, `std_msgs/msg/String` |
| Velocity output | `/TBN/cmd_vel`, `geometry_msgs/msg/Twist` |
| Demo feedback | `/qwen_demo/status`, `std_msgs/msg/String` |
| Immediate software stop | `/qwen_demo/stop`, `std_msgs/msg/Empty` |

The checked-in `mpose_consumer` controller accepts startup goals only, so this
demo has its own executor. Do not run that controller or teleop simultaneously.
The checked-in consumer launch currently comments out its controller, but the
commands in its `start_demo.bash` can start controllers separately.

**Tracking configuration:** the checked-in `mpose_rt/start_multi_demo.bash`
selects `config_multi_see2.json`, whose color ranges currently enable only
`bot1_marker`, `botw_marker`, and `arena1_marker`. Use your already calibrated
four-bot tracking configuration for the four-bot demo. The repository's
`config_multi_see1.json` contains four bot labels, but its camera/color settings
are not interchangeable with See3CAM 2. Do not change them blindly.

## 1. Check the demo configuration

Edit `demo_config.json` for the actual arena:

- `bounds` is `[xmin, xmax, ymin, ymax]`. The example assumes `[0, 3, 0, 3]`,
  consistent with the positive-coordinate examples in your consumer script.
  If the marker is at the centre with aligned axes, use `[-1.5, 1.5, -1.5, 1.5]`.
  Establish +X/+Y physically before driving; these are arena-frame coordinates.
- Match each robot's pose topic, child `marker` and velocity topic exactly.
  Defaults expect `rel_pose_node` with `remap:=false`.
- `heading_offset_rad` is the angle from marker +X to robot forward about
  marker +Z, as in the existing controller. Check forward direction for each
  mounting. Zero is an example, not a calibration result.
- `radius` is a conservative footprint radius **about the tracked marker**,
  including any marker offset from the robot centre. The example is 0.23 m;
  measure your robots, especially the larger platform.
- Every robot physically in the arena must be represented and tracked. For a
  one-bot test, remove the other robots physically, then remove their entries
  from a copy of the config. Never hide an untracked stationary obstacle by
  simply deleting its config entry.

Goals and measured positions must remain radius + `boundary_margin` from the
edges. Routes must clear other bots by both radii + `clearance` + twice
`distance_tolerance`. Blocked routes are rejected; Qwen can propose intermediate
waypoints, but this demo has no general obstacle planner or automatic retry.

## 2. Start the existing tracking pipeline

Use your working multi-marker inference and `mpose_producer` setup. If your
consumer launch is already publishing relative poses, leave it running. Otherwise,
in a terminal with the existing ROS workspace sourced, start only the relative
pose node:

```bash
ros2 run mpose_consumer rel_pose_node --ros-args \
  -p input_topic_prefix:=/mpose/poses \
  -p input_message_type:=PoseStamped \
  -p output_topic_prefix:=/relative_pose/estimated \
  -p remap:=false

# In another sourced terminal:
ros2 topic echo /relative_pose/estimated/bot1_marker/bot1_marker --once
ros2 topic info /TB1/cmd_vel --verbose
```

Use the same working ROS domain/network configuration as the existing consumer.
Synchronize clocks when camera/ROS nodes run on different computers: the demo
checks both the source timestamp and elapsed local receipt time. It rejects
observations older than 0.5 s or more than 0.1 s in the future by default.
Verify that the robot subscribes to `Twist`, not `TwistStamped`.

## 3. Start or reuse Qwen

Reuse the running vLLM server if it already works. The client must use its exact
API key and model name. The original camera clients hardcode a different key
from the original server script; the new client reads `QWEN_API_KEY` instead.

To start a server using the existing vLLM environment:

```bash
# In your existing vLLM environment, from this repository:
export QWEN_API_KEY='your-local-demo-key'
bash start_qwen_tbot.bash
```

The launcher retains `Qwen/Qwen2.5-VL-3B-Instruct-AWQ` and the existing serving
settings, with configurable host/port/GPU memory. Its default host is localhost.
If Qwen is on another laptop, set `QWEN_HOST=0.0.0.0` there and set the client
`QWEN_API_URL=http://SERVER_LAN_IP:8000/v1`. Use your trusted lab network.

The inherited GPU allocation default is 0.85. If MegaPose shares that GPU, use
a separate available GPU/laptop or set `QWEN_GPU_MEMORY_UTILIZATION` to a value
that fits the free VRAM; 0.85 is not a shared-GPU recommendation. Keep vLLM and
ROS Python environments separate. This client requires no pip installs.

## 4. Dry run first

In a terminal with the **same ROS distribution/workspace as your working
consumer** sourced, use its system Python (Humble typically uses Python 3.10,
Jazzy Python 3.12). You do not need to build this repository with colcon.

```bash
cd /path/to/qwen_controller
export QWEN_API_KEY='your-local-demo-key'  # Match the running server
python3 -m qwen_tbot --config demo_config.json
```

The default mode creates **no velocity publishers**, including zero-velocity
publishers. Type `status` to inspect readiness, then a task such as:

```text
Move bot1 to x=1.2, y=0.5. Leave the other robots where they are.
Arrange the four bots in a horizontal line at y=1.5 with generous spacing.
Arrange the bots into a square centred in the arena.
```

Only use target locations/routes that fit your actual initial positions. Each
reply is schema-checked, checked against bounds and current robot positions,
and printed. Malformed, truncated, blocked, or unknown-robot plans are rejected.
The client uses vLLM's `/v1/chat/completions` with JSON object output; see the
[vLLM server documentation](https://docs.vllm.ai/en/latest/serving/openai_compatible_server/).

## 5. Execute and record

Exit the preview with `quit`, stop existing controllers/teleop, then:

```bash
python3 -m qwen_tbot --config demo_config.json --execute
```

Start with one short move, verify heading, then try sequential formation goals.
The example limits speeds to 0.08 m/s and 0.25 rad/s. `status` shows poses and
readiness. Reaching each goal produces feedback in the terminal and on
`/qwen_demo/status`. The model is called once per user command; it does not
receive an automatic completion/replanning loop in this first version.

`stop` + Enter, `stop all`, `stop all robots`, Ctrl+C, or the following command
stop execution without waiting for Qwen:

```bash
ros2 topic pub --once /qwen_demo/stop std_msgs/msg/Empty '{}'
```

Stops clear the plan and invalidate pending model replies. Tracking loss/reset,
missing/stale observations for any configured bot, boundary violations, a
blocked path, or a 90 s goal timeout cancel execution. Recovery requires a new
user command. The executor also checks once per second for competing velocity
publishers; this is a diagnostic guard, not command arbitration.

This is a supervised, clear-arena demo. It knows only tracked robot footprints;
people and untracked obstacles are not detected. Separation checks are
conservative geometric checks, not a collision-avoidance guarantee. Shutdown
sends repeated zero commands; process kills, network loss, and machine failure
still require a working robot-side velocity watchdog and an accessible stop.

## Validation

```bash
python3 -m unittest discover -s tests -v
python3 -m compileall -q qwen_tbot
bash -n start_qwen_tbot.bash
```

Tests cover malformed/out-of-bounds plans, reset and stale-pose cancellation,
replayed observations, stale replies after stop, sequential control, collision
checks, a numerical closed-loop two-bot rollout, and an actual HTTP exchange
against a local fake Qwen server. They do not require ROS, a GPU, or network
model downloads. ROS/DDS integration, real Qwen generation, and physical robot
motion must still be checked in the lab.
