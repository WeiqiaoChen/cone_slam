# cone_slam

**Graph-Based SLAM for cone mapping** — uses camera cone detections (x, y, z) and FAST-LIO2 odometry (x, y, z, roll, pitch, yaw) to build a globally consistent cone landmark map.

---

## Architecture

```
FAST-LIO2 Odometry ──────┐
  /Odometry               │
  (x,y,z,roll,pitch,yaw)  ▼
                    ┌─────────────┐      ┌──────────────────┐
Camera Detections──►│ ConeSlamNode│──────► GraphSlam (g2o)  │
  /cone_detections  │             │      │  SE3 pose nodes  │
  (x, y, z, color) │  Sliding    │      │  XYZ lm nodes    │
                    │  Window     │      │  SE3 odom edges  │
                    │             │      │  SE3↔XYZ obs     │
                    └──────┬──────┘      │  edges           │
                           │             └──────────────────┘
                    ┌──────▼──────┐
                    │ ConeManager │  ← Data Association
                    │  (EKF upd.) │     (Mahalanobis gating
                    └──────┬──────┘      + color gating)
                           │
                    /cone_map (confirmed landmarks)
                    /cone_slam/markers (RViz cylinders)
                    /cone_slam/path (vehicle trajectory)
```

---

## Dependencies

| Library | Purpose |
|---------|---------|
| ROS2 Humble/Iron | Middleware |
| g2o | Nonlinear least-squares graph optimization |
| Eigen3 | Linear algebra |
| SuiteSparse/CHOLMOD | Sparse linear solver for g2o |
| FAST-LIO2 | Lidar odometry (external) |

### Install g2o
```bash
sudo apt install ros-humble-g2o   # or build from source
sudo apt install libsuitesparse-dev
```

---

## Build

```bash
# Clone into your ROS2 workspace
cd ~/ros2_ws/src
git clone <this_repo>

# Build
cd ~/ros2_ws
colcon build --packages-select cone_slam --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

---

## Run

```bash
# Default topics
ros2 launch cone_slam cone_slam.launch.py

# Custom topics
ros2 launch cone_slam cone_slam.launch.py \
  odom_topic:=/your/odom \
  cone_topic:=/your/cones
```

---

## Topics

### Subscribed

| Topic | Type | Description |
|-------|------|-------------|
| `/Odometry` | `nav_msgs/Odometry` | FAST-LIO2 pose output |
| `/cone_detections` | `cone_slam/ConeArray` | Camera cone detections in vehicle frame |

### Published

| Topic | Type | Description |
|-------|------|-------------|
| `/cone_map` | `cone_slam/ConeMapStamped` | Confirmed cone landmarks (global frame) |
| `/cone_slam/markers` | `visualization_msgs/MarkerArray` | RViz cylinders (color-coded) |
| `/cone_slam/path` | `nav_msgs/Path` | Keyframe vehicle trajectory |

---

## Message Formats

### `ConeArray.msg` (input)
```
std_msgs/Header header
geometry_msgs/Point[] positions    # x, y, z in vehicle frame
int32[] colors                     # 0=unknown, 1=yellow, 2=blue, 3=orange
float32[] confidences
```

### `ConeMapStamped.msg` (output)
```
std_msgs/Header header
int32[] ids
geometry_msgs/Point[] positions    # global x, y, z
int32[] colors
int32[] observation_count
```

---

## Key Parameters (`config/cone_slam_params.yaml`)

| Parameter | Default | Description |
|-----------|---------|-------------|
| `window_size` | 20 | Max keyframe poses in sliding window |
| `keyframe_dist` | 0.5 m | Min distance between keyframes |
| `keyframe_angle` | 0.2 rad | Min rotation between keyframes |
| `association_dist_threshold` | 1.5 m | Max distance for cone association |
| `mahalanobis_threshold` | 3.0 | Chi-square gate for association |
| `min_observations_to_confirm` | 3 | Observations before cone is confirmed |
| `g2o_iterations` | 10 | Optimizer iterations per window |
| `use_robust_kernel` | true | Huber kernel for outlier rejection |

---

## Algorithm Details

### Graph Structure
- **Pose nodes** (`VertexSE3`): 6-DOF vehicle keyframes from FAST-LIO2
- **Landmark nodes** (`VertexPointXYZ`): 3D cone positions (marginalized)
- **Odometry edges** (`EdgeSE3`): Relative transform between consecutive poses
- **Observation edges** (`EdgeSE3PointXYZ`): Pose → cone observation

### Sliding Window
- Maintains last N keyframe poses
- Anchor (oldest pose) is fixed to prevent gauge freedom
- New keyframes triggered by distance OR rotation thresholds

### Data Association
1. **Color gating**: YELLOW ↔ YELLOW, BLUE ↔ BLUE only
2. **Euclidean pre-filter**: Fast reject beyond `association_dist_threshold`
3. **Mahalanobis gating**: Proper uncertainty-aware matching
4. **EKF update**: Position fused with decreasing covariance per observation

### Optimization
- g2o Levenberg-Marquardt with CHOLMOD sparse solver
- Landmarks marginalized via Schur complement (efficient)
- Huber robust kernel on observation edges (handles false detections)

---

## RViz Visualization

Cones are published as **colored cylinders**:
- 🟡 Yellow cones
- 🔵 Blue cones  
- 🟠 Orange cones
- ⬜ Unknown color

Each cone label shows: `C<id>(<observation_count>)`

---

## Tuning Tips

**Noisy camera detections?**
→ Increase `obs_noise_x/y`, increase `mahalanobis_threshold`

**Too many false landmarks?**
→ Increase `min_observations_to_confirm` to 4-5

**Slow loop / high CPU?**
→ Reduce `window_size` or `g2o_iterations`

**Landmark positions jumping?**
→ Enable `use_robust_kernel: true`, reduce `robust_kernel_delta`
