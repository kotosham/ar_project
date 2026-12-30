# Runbook

ROS 2 Jazzy, `robust` branches of both companion repositories.
Choose **Sim or Real**, then **FLAT or VLA**. Do not mix their bringups.

| Mode | Detector | Mission flag |
| --- | --- | --- |
| FLAT, base vision language module | Continuous tracker publishing `/target_pixel` | `false` |
| VLA, semantic action planner | `detect_target_server` and `planner_orchestrator` | `true` |

VLA retains `vlm` in code, launch arguments, topics, and log names.

**Contents:** [Setup](#1-setup), [Sim](#2-sim), [Real](#3-real),
[Readiness and Mission](#4-readiness-and-mission), [Logs and Diagnostics](#5-logs-and-diagnostics).

## 1. Setup

### Install and Build

Place both repositories on their `robust` branches under `~/ros2_ws/src/`.
Install ROS dependencies with `rosdep`; Sim additionally needs Gazebo Harmonic
and `ros_gz`. The `ar_project` build includes the CAN hardware plugin even
on a simulation host, so its CANopen build dependencies must also be installed.

Laptop or simulation host:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
```

Pi needs `ar_project`, its dependencies, and only `object_tracking_msgs` from
the companion repository, not ML packages or weights:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to ar_project search_coordinator
```

On the laptop or simulation host, create the ML environment. The PyTorch command
below reflects the existing CUDA setup; select compatible wheels for the host.

```bash
python3 -m venv --system-site-packages ~/.venvs/ros-jazzy-ml
source ~/.venvs/ros-jazzy-ml/bin/activate
pip install torch torchvision --index-url https://download.pytorch.org/whl/cu124
pip install -r ~/ros2_ws/src/object_tracking/requirements.txt
pip install git+https://github.com/ChaoningZhang/MobileSAM.git
```

Provision checkpoints using
[Model Setup](https://github.com/kotosham/object_tracking/blob/robust/docs/model_weights.md).
For VLA, create local `planner_orchestrator/vlm.env` from `vlm.env.example`
and fill `VLM_BASE_URL`, `VLM_API_KEY`, and `VLM_MODEL`. Do not overwrite
an existing configuration or commit credentials.

### Prefix in Every Terminal

Run this first, then the environment-specific prefix in Sim or Real below:

```bash
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS ROS_AUTOMATIC_DISCOVERY_RANGE ROS_DISCOVERY_SERVER FASTDDS_BUILTIN_TRANSPORTS FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DISABLE_ROS2CLI_DAEMON=1
```

**VLA only:** also load credentials in the terminal starting the planner
(Sim VLA T1 or Real laptop T3):

```bash
set -a
source ~/ros2_ws/src/object_tracking/planner_orchestrator/vlm.env
set +a
```

## 2. Sim

One Gazebo host, `use_sim_time=true`, `/odom`, simulated
`/camera/camera/*`. No Pi hardware, RealSense driver, physical camera relay,
or `map_odom_relay`. RTAB-Map publishes map TF directly.

After the common prefix, run in every simulation terminal:

```bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_IP=127.0.0.1
```

Use the same `ROS_DOMAIN_ID` in all terminals. The default world
`flat_detect.world` contains a bus billboard; use `bus` as its mission target.
For a frontier-only world, pass
`world:=$(ros2 pkg prefix ar_project)/share/ar_project/worlds/oscillation.world`.

### FLAT

**T1, base stack:** Gazebo, RGB-D, scan, SLAM, Nav2, frontiers, coordinator.

```bash
ros2 launch ar_project flat_sim_bringup.launch.py gui:=true rviz:=true
```

**T2, required continuous detector.** The current `sam_node.launch.py` does
not forward simulation time, so start its node directly:

```bash
~/.venvs/ros-jazzy-ml/bin/python -m object_tracking.rgb_tracker_node \
  --ros-args \
  -p use_sim_time:=true \
  -p model_mode:=dino_mobilesam \
  -p tracking_mode:=continuous \
  -p use_compressed_input:=false \
  -p use_depth_input:=true \
  -p depth_topic:=/camera/camera/aligned_depth_to_color/image_raw \
  -r /image_in:=/camera/camera/color/image_raw
```

**T3, optional experiment logger:** the FLAT base launch does not start one.

```bash
ros2 run fleet_comms flat_mission_logger --ros-args \
  -p use_sim_time:=true -p run_id:=sim_flat_bus_001
```

### VLA

**T1, complete stack.** Load the VLA credentials from section 1 first.
Do not start this together with FLAT T1; it includes the same base stack.

```bash
ros2 launch ar_project vlm_sim_bringup.launch.py \
  start_edge:=true \
  detector_model_mode:=dino \
  vlm_log_run_id:=sim_vla_bus_001
```

`start_edge:=true` starts the detector and planner. Monitoring and the VLA
logger start by default. `use_mock:=true` is for integration checks without
Qwen, not model-performance experiments. Continue with section 4.

## 3. Real

Pi owns motors, RealSense, local scan, EKF, Nav2, and skills. The laptop owns
the camera relay, RTAB-Map, frontiers, perception, monitoring, and VLA planner.
All nodes use wall-clock time, `use_sim_time=false`.

Configure [Zenoh transport](../deploy/transport/README.md) and
[clock synchronization](../deploy/time_sync/README.md) first.
After the common prefix, run on **both hosts in every terminal**:

```bash
source ~/ros2_ws/src/ar_project/deploy/transport/transport_env.sh
```

Complete the [Physical Validation Checklist](HIL_BRINGUP_CHECKLIST.md) before
autonomous motion. Collision Monitor is hardware-default off; enable it with
`use_collision_monitor:=true` on Pi T1 only after validating scan, TF, and the
stop chain. Do not launch a second hardware instance.

### Pi, Both Modes

**T1, hardware and control:**

```bash
ros2 launch ar_project hardware_bringup.launch.py
```

**T2, RealSense:**

```bash
ros2 launch ar_project realsense_rgbd_pi.launch.py \
  rgb_camera.color_profile:=640x480x6 \
  depth_module.depth_profile:=424x240x6
```

**T3, map correction relay:**

```bash
ros2 run search_coordinator map_odom_relay --ros-args -p use_sim_time:=false
```

**T4, Nav2:**

```bash
ros2 launch ar_project navigation_launch.py \
  use_sim_time:=false odom_topic:=/odometry/filtered
```

**T5, coordinator and skills:**

```bash
ros2 run search_coordinator coordinator_node --ros-args \
  -p use_sim_time:=false \
  -p approach_max_goal_step_m:=1.2 \
  -p approach_direct_clearance_m:=0.55
```

The two approach values override node defaults for hardware. Other established
settings are already defaults, including bounded unknown-space probes up to
0.6 m and FLAT scan timing of 4 s initial detection, 2 s settling, and 4 s
detection per stable view.

### Laptop

**T1, relay, SLAM, frontiers, dashboard, logger.** Select one command.

FLAT:

```bash
ros2 launch ar_project edge_bringup.launch.py \
  flat_log_run_id:=flat_scene_1 start_vlm_logger:=false
```

VLA:

```bash
ros2 launch ar_project edge_bringup.launch.py \
  vlm_log_run_id:=vlm_scene_1 start_flat_logger:=false
```

**T2, required detector.** Select the matching mode.

FLAT, continuous target stream:

```bash
ros2 launch object_tracking sam_node.launch.py \
  model_mode:=dino_mobilesam \
  tracking_mode:=continuous \
  use_compressed_input:=false \
  image_topic:=/camera_edge/color/image_raw \
  use_depth_input:=true \
  depth_topic:=/camera_edge/aligned_depth_to_color/image_raw
```

VLA, on-demand target and context detection:

```bash
~/.venvs/ros-jazzy-ml/bin/python -m object_tracking.detect_target_server \
  --ros-args \
  -p image_topic:=/camera_edge/color/image_raw \
  -p depth_topic:=/camera_edge/aligned_depth_to_color/image_raw \
  -p target_conf_default:=0.60
```

The relay must be the laptop's only camera-stream ingress: keep SLAM, detector,
and planner on local `/camera_edge/*`, not raw Pi image topics.
The action detector needs the explicit 0.60 threshold; its bare node default
is 0.50. The continuous tracker already defaults to 0.60.

**T3, VLA planner only.** Load the VLA credentials from section 1 first.

```bash
~/.venvs/ros-jazzy-ml/bin/python -m planner_orchestrator.orchestrator_node
```

FLAT requires neither T3 nor API credentials.
Dashboard: `http://localhost:8088`.

**Optional RViz, another laptop terminal:**

```bash
ros2 launch ar_project rviz_launch.py \
  use_sim_time:=false \
  config:=$(ros2 pkg prefix ar_project)/share/ar_project/config/rtabmap_rgbd.rviz
```

## 4. Readiness and Mission

Bringup timers do not guarantee readiness. Before dispatching, check these
on the simulation host or Pi:

```bash
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 lifecycle get /bt_navigator
ros2 topic info /frontiers -v
```

Nav2 nodes must be active. `/frontiers` needs a `frontier_extractor`
publisher; a topic name alone is not proof. Confirm fresh `/scan`, odometry,
and map. In Real, also check fresh laptop-local RGB-D and map corrections.
In Sim, confirm `/clock` advances.

For FLAT, `ros2 topic info /target_pixel -v` must show the continuous tracker.
Points appear only after a prompt and a valid depth-backed detection.
For VLA, `ros2 action list` must include `/detect_target`.

In a new terminal on the laptop or simulation host, use its matching prefix and
send **one** mission. Replace `<target>` with the actual object description
(`bus` in the default simulation):

```bash
# FLAT
ros2 run fleet_comms send_mission "<target>" false
```

```bash
# VLA
ros2 run fleet_comms send_mission "<target>" true
```

`/seek_object` is the shared entry point. `/vlm_mission` is internal.
Keep the physical emergency stop available; Ctrl+C in the sender is not an
emergency stop.

## 5. Logs and Diagnostics

Real edge bringup starts the selected logger; Sim VLA starts its logger, while
Sim FLAT uses optional T3. Do not start duplicate loggers for the same file.
Each `run_id` is the exact basename, without an added mode prefix:

```text
~/ros2_ws/experiment_logs/flat_missions/<run_id>.csv
~/ros2_ws/experiment_logs/flat_missions/<run_id>.jsonl
~/ros2_ws/experiment_logs/vlm_missions/<run_id>.csv
~/ros2_ws/experiment_logs/vlm_missions/<run_id>.jsonl
```

| Symptom | First check |
| --- | --- |
| No motion | Nav2 lifecycle, stop state, watchdog, `/cmd_vel_out`, optional `/cmd_vel_collision_safe`, `/diff_cont/cmd_vel`. |
| Collision Monitor blocks turning | Its lifecycle, scan age, and camera-to-base TF before changing safety settings. |
| RGB target but no approach | Valid aligned depth, image age, then coordinator goal-rejection and Nav2 reasons. |
| Camera or SLAM stalls on hardware | Laptop image consumers use `/camera_edge/*`; inspect relay stamps, Pi load, network, and clock offset. |
| `NO_FRONTIER` | Extractor publisher, unknown cells in `/map`, and frontier filters. |
| Simulation detector drops frames | Simulation clock and camera topic configuration, not hardware image-age workarounds. |

API fallback requires the edge process to remain alive; it is not guaranteed
search continuation after laptop or Wi-Fi loss. Existing FLAT timing telemetry
is not an unbiased inference benchmark. See
[Modes](architecture/MODES.md), [Experiment Protocol](VLM_EXPERIMENT_PROTOCOL.md),
and [Gazebo Validation](architecture/GAZEBO_WSL_TESTING.md) for details.
