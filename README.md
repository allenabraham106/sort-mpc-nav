# Real-Time Crowd Navigation with SORT + MPC

A ROS2-based social navigation system that enables a robot to navigate smoothly through dynamic crowds of moving people in real time. The system combines SORT (Simple Online and Realtime Tracking) for pedestrian perception with Model Predictive Control (MPC) for trajectory optimization — allowing the robot to anticipate future pedestrian positions and plan smooth, collision-free paths proactively.

Deployed on an NVIDIA Jetson AGX Xavier with an Intel RealSense D455 depth camera. Detection runs at 48 FPS using a TensorRT FP16-optimized YOLOv8n model.

---

## Demo

> Phase 1 — RViz2 Simulation

The robot (blue cube) navigates toward a user-clicked goal while dynamically replanning its path (green markers) around 7 randomly spawned pedestrians (orange spheres). Pedestrian velocities are estimated in real time using Kalman filtering with Hungarian matching for robust ID assignment.

https://github.com/user-attachments/assets/ecb38c4a-9e08-4e67-a38a-4422618dff96

> Phase 2 — Real Perception (RealSense D455 + Jetson AGX Xavier)

Intel RealSense D455 → YOLOv8n TensorRT FP16 on Jetson → SORT tracking → MPC navigation. Split-screen demo showing raw camera feed alongside the RViz2 top-down map.

*[Phase 2 demo video coming soon]*

---

## Benchmarks (Jetson AGX Xavier)

| Metric | Value |
|---|---|
| YOLOv8n PyTorch inference | 38.1ms / 26.3 FPS |
| YOLOv8n TensorRT FP16 | 20.7ms / **48.3 FPS** |
| TensorRT speedup | 1.84x |
| Perception latency (end-to-end) | TBD — Phase 2 |
| MPC solve time (7 pedestrians) | TBD — Phase 2 |
| Min pedestrian clearance | TBD — Phase 2 |
| Goal reach rate | TBD — Phase 2 |

---

## Architecture

### Phase 1 — Simulation

```
pedestrian_sim (C++)
  7 random pedestrians, bouncing boundaries
       ↓
/pedestrian_detections (PoseArray)
       ↓
sort_tracker (Python)
  Kalman filter per track
  Hungarian matching for ID assignment
       ↓
/tracked_states (TrackedPedestrianArray)
       ↓
mpc_planner (Python)
  CasADi IPOPT optimizer
  10-step receding horizon
       ↓
/mpc_path + /robot_marker → RViz2
```

### Phase 2 — Real Perception

```
Intel RealSense D455
  RGB 640x480 @ 15fps
  Depth 640x480 @ 15fps
       ↓
perception_node (Python) — Jetson AGX Xavier
  YOLOv8n TensorRT FP16 → bounding boxes (class=person)
  Depth lookup at bbox center → metric distance
  Back-projection → (X, Y, Z) in camera frame
       ↓
/pedestrian_detections (PoseArray)
       ↓
sort_tracker (Python)
  Kalman filter per track
  Hungarian matching for robust ID assignment
       ↓
/tracked_states (TrackedPedestrianArray)
       ↓
mpc_planner (Python)
  CasADi IPOPT optimizer
  Dynamic pedestrian count
       ↓
/mpc_path + /robot_marker → RViz2
```

### Phase 2b — 3D Person Tracker (RTMPose + aligned depth, base_link)

```
Intel RealSense D455 (color + depth aligned to color, synced)
       ↓
person_tracker_3d (Python)
  YOLOv8n → person boxes
  RTMPose-s → 17 COCO keypoints per box
  Median depth under shoulders + hips → 3D point (camera optical frame)
  tf2: camera_color_optical_frame → camera_link → base_link
       ↓
/pedestrian_detections (PoseArray, frame base_link)
       ↓
sort_tracker → /tracked_states (+ header) → mpc_planner (frame_id: base_link)
```

Keypoints instead of the box center: the center of a person box often lands on the background (between legs, next to an arm); shoulders and hips are almost always on the body, and the median of the four ignores one that is occluded.

---

## How It Works

### SORT — Perception Brain

**Simple Online and Realtime Tracking** assigns a persistent ID to each pedestrian and estimates their current velocity vector using a Kalman filter. The filter maintains a state vector `[px, py, vx, vy]` per track, running a predict-update cycle at 10Hz. Velocity is never directly measured — it is inferred by watching how position changes over time.

**Hungarian matching** solves the data association problem each frame — matching new YOLOv8 detections to existing Kalman filter tracks by minimizing total assignment distance. This prevents ID switches when detections arrive in a different order across frames.

- Subscribes to `/pedestrian_detections` (`PoseArray`) — raw 3D positions from perception node or sim
- Publishes `/tracked_states` (`TrackedPedestrianArray`) — position + velocity per tracked pedestrian

### MPC — Control Brain

**Model Predictive Control** is a receding-horizon optimizer. Every 300ms it asks: *given where each pedestrian is heading, what is the smoothest path from my current position to the goal?*

It uses **CasADi with the IPOPT solver** to minimize a cost function over a 10-step, 3-second prediction horizon:

| Cost Term | Weight | Purpose |
|---|---|---|
| Distance to goal | 1.0 | Pull robot toward destination |
| Path smoothness (jerk) | 3.0 | Prevent jerky movement |
| Pedestrian proximity | 2.0 | Repel robot from predicted crowd positions |

The optimizer solves for the full future trajectory, executes only the first step (receding horizon), then replans next cycle.

- Subscribes to `/tracked_states` and `/clicked_point` (RViz2 goal)
- Publishes `/mpc_path` and `/robot_marker` for RViz2 visualization

### Custom ROS2 Messages

```
TrackedPedestrian.msg
  int32 id
  float64 px
  float64 py
  float64 vx
  float64 vy

TrackedPedestrianArray.msg
  std_msgs/Header header        # frame_id is the frame px/py are in
  TrackedPedestrian[] pedestrian
```

---

## Tech Stack

| Component | Technology |
|---|---|
| Framework | ROS2 Jazzy (dev) / ROS2 Galactic (Jetson) |
| Language | C++ (sim node) + Python (tracker, planner, perception) |
| MPC Solver | CasADi + IPOPT |
| Kalman Filter | filterpy |
| Detection | YOLOv8n (Ultralytics) — TensorRT FP16 on Jetson |
| Depth Sensor | Intel RealSense D455 |
| Edge Hardware | NVIDIA Jetson AGX Xavier (Volta GPU) |
| Visualization | RViz2 |

---

## Setup

### Prerequisites

```bash
# ROS2 Jazzy (development machine)
sudo apt install ros-jazzy-desktop

# Python dependencies
pip install filterpy casadi numpy scipy --break-system-packages

# Jetson only
pip install ultralytics
sudo apt install ros-galactic-realsense2-camera
```

### Clone and Build

```bash
cd ~/ros2_ws/src
git clone https://github.com/allenabraham106/sort-mpc-nav.git
cd ~/ros2_ws
colcon build --packages-select sort_mpc_nav
source install/setup.bash
```

### Run — Simulation Mode

```bash
ros2 launch sort_mpc_nav sim.launch.py
```

Once RViz2 opens:
1. Add `/pedestrian_markers` → MarkerArray
2. Add `/mpc_path` → MarkerArray
3. Add `/robot_marker` → Marker
4. Click **Publish Point** and click anywhere on the grid to set a goal

### Run — RealSense Mode (Jetson)

```bash
ros2 launch sort_mpc_nav realsense.launch.py
```

Point the RealSense D455 at people walking around. Click a goal in RViz2.

---

### Run — 3D Person Tracker (Docker, any Linux laptop)

The image has ROS 2 Humble, the RealSense driver, RViz2, YOLOv8 and RTMPose with weights cached. YOLO and RTMPose run on an NVIDIA GPU when there is one (`device:=auto`, the default; `docker/run.sh` passes the GPU in if the NVIDIA Container Toolkit is installed) and on the CPU otherwise.

```bash
mkdir -p ~/sort_mpc_ws/src && cd ~/sort_mpc_ws/src
git clone https://github.com/allenabraham106/sort-mpc-nav.git && cd sort-mpc-nav
docker build -t sort-mpc-nav:humble docker/
docker/run.sh colcon build --symlink-install
docker/run.sh python3 -m pytest -q src/sort-mpc-nav/test
```

No camera (test photo + flat 3 m depth):

```bash
docker/run.sh ros2 launch sort_mpc_nav rtmpose_realsense.launch.py camera:=fake
```

RealSense plugged in (USB 3). `cam_*` is where the camera sits relative to `base_link` (m, rad; pitch > 0 = tilted down):

```bash
docker/run.sh ros2 launch sort_mpc_nav rtmpose_realsense.launch.py cam_z:=1.0 cam_pitch:=0.0
```

In RViz (Fixed Frame `base_link`): the camera panel shows boxes, skeletons and the depth used per person; orange spheres + cyan skeletons are raw 3D detections; cylinders are SORT tracks (ID + speed, arrow = velocity). Click **Publish Point** in front of the camera to give the MPC a goal.

Useful launch arguments: `device:=cpu` / `device:=cuda:0` (override `auto`), `pose_backend:=rtmlib` (ONNX RTMPose, no mmcv), `detector_model:=/path/yolov8n.engine`, `rviz:=false`, `foxglove:=true`, `camera:=none` (camera driver runs elsewhere).

### Tuning

All thresholds, SORT settings and MPC weights are in [`config/person_tracker.yaml`](config/person_tracker.yaml), with a comment on each.

- **While it runs** (no restart), from a second terminal (`docker/run.sh`) or Foxglove's Parameters panel:
  ```bash
  ros2 param set /sort_tracker max_match_distance 1.5
  ros2 param set /mpc_planner pedestrian_weight 4.0
  ros2 param list /person_tracker_3d
  ```
  Decimal settings need a decimal (`1.0`, not `1`). Startup-only settings (topics, frames, `max_rate`) are refused with a message.
- **Keep what worked:** `ros2 param dump /sort_tracker` and copy the values into the YAML.
- **Startup-only settings:** edit the YAML, Ctrl+C, relaunch (no rebuild with `--symlink-install`). For a separate set of values: `params_file:=/ws/src/sort-mpc-nav/config/my_values.yaml`.

### Foxglove instead of RViz

```bash
docker/run.sh ros2 launch sort_mpc_nav rtmpose_realsense.launch.py rviz:=false foxglove:=true
```

Open [app.foxglove.dev](https://app.foxglove.dev) or the Foxglove desktop app → **Open connection** → Foxglove WebSocket → `ws://localhost:8765` (from another laptop on the same network: `ws://<this machine's IP>:8765`; on Fedora open the port with `sudo firewall-cmd --add-port=8765/tcp`). Useful panels:

- **3D**: display frame `base_link`; enable `/person_tracker/markers`, `/tracked_markers`, `/mpc_path`, `/robot_marker`. Its **Publish → Point** tool sends goals on `/clicked_point`.
- **Image**: `/person_tracker/debug_image`.
- **Parameters**: every node's settings, editable live (same as `ros2 param set`).
- **Plot**: e.g. `/tracked_states.pedestrian[:].vx` to see velocity estimates settle.
- **Raw Messages**: `/tracked_states` or `/pedestrian_detections`.

## Roadmap

- [x] Phase 1 — 2D simulation with dynamic pedestrian spawning
- [x] SORT tracker with Kalman filter velocity estimation
- [x] Hungarian matching for robust ID assignment
- [x] MPC trajectory optimization with CasADi
- [x] Dynamic pedestrian count (no hardcoded limits)
- [x] Custom ROS2 message types
- [x] YOLOv8n TensorRT FP16 on Jetson AGX Xavier (48.3 FPS)
- [x] Intel RealSense D455 integration
- [x] Perception node — YOLOv8n + depth back-projection → 3D positions
- [x] 3D person tracker — YOLOv8n + RTMPose keypoints + aligned depth → base_link
- [ ] Phase 2 demo video — split screen camera + RViz2
- [ ] Full benchmark table from real hardware run
- [ ] Depth Anything V2 TensorRT (monocular depth)
- [ ] Social Force Model for improved pedestrian prediction
- [ ] LSTM trajectory predictor

---

## About

Built during co-op at the University of Waterloo Robotics Team. Motivated by humanoid robotics and the challenge of making robots navigate safely alongside humans in unstructured environments.

**Allen Abraham** — Applied Mathematics (Controls & Communications), University of Waterloo
[GitHub](https://github.com/allenabraham106)