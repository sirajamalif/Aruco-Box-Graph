# ERC ArUco Box Graph (ROS 2)

Detect **ArUco boxes** (single or multi‑marker boxes), estimate their poses, and publish a **graph** (nodes = boxes, edges = nearest neighbors / distance threshold) for RViz.  

---

## Features

- Subscribes to a monocular camera (`/camera/image_raw`, `/camera/camera_info`)
- Detects ArUco markers (OpenCV), estimates per‑marker poses
- Fuses multiple markers into **box** poses:
  - `group_by_ids`: average per‑box member markers
  - `known_faces`: use per‑face transforms (if provided in `config/boxes.yaml`)
- Publishes:
  - `/aruco/box_poses` — `geometry_msgs/PoseArray`
  - `/aruco/box_ids` — `std_msgs/Int32MultiArray`
  - `/aruco/graph` — `visualization_msgs/MarkerArray`
  - `/aruco/debug_image` — `sensor_msgs/Image` (optional overlay)
- RViz config included

---

## Directory Layout

```

aruco\_box\_graph/
├─ package.xml
├─ setup.py
├─ setup.cfg
├─ README.md
├─ launch/
│  └─ aruco\_box\_graph.launch.py
├─ config/
│  ├─ node.yaml
│  └─ boxes.yaml
├─ rviz/
│  └─ aruco\_graph.rviz
└─ aruco\_box\_graph/
├─ **init**.py
├─ aruco\_graph\_node.py
└─ webcam\_pub.py        # optional fallback webcam publisher with approx CameraInfo

````

---

## Prerequisites

- **ROS 2 Humble** (Ubuntu 22.04; WSL2 or native)
- Python 3.10
- OpenCV (`python3-opencv`)
- For WSL2 + USB webcam: `usbipd-win ≥ 5.0` on Windows

Install core deps (Ubuntu/WSL):
```bash
sudo apt update
sudo apt install -y python3-opencv ros-humble-cv-bridge \
  ros-humble-v4l2-camera v4l-utils
````

---

## Quickstart (TL;DR)

```bash
# 1) Build the package
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y || true
colcon build --symlink-install
source install/setup.bash

# 2) Start a camera publisher (pick ONE)
# A) Recommended: v4l2_camera under /webcam namespace
source /opt/ros/humble/setup.bash
ros2 run v4l2_camera v4l2_camera_node --ros-args \
  -p video_device:=/dev/video0 \
  -p image_size:="[640,480]" \
  -r image_raw:=/webcam/image_raw \
  -r camera_info:=/webcam/camera_info

# 3) Launch the ArUco graph node
#    If using /webcam namespace:
source ~/ros2_ws/install/setup.bash
ros2 launch aruco_box_graph aruco_box_graph.launch.py camera_ns:=/webcam

# 4) Visualize
rviz2 -d $(ros2 pkg prefix aruco_box_graph)/share/aruco_box_graph/rviz/aruco_graph.rviz
# In RViz set "Fixed Frame" = camera_link (if needed)
```

---

## Step‑by‑Step (Detailed)

### 1) Build

```bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y || true
colcon build --symlink-install
source install/setup.bash
```

### 2) (WSL2 only) Expose your USB webcam to Linux

In **Windows PowerShell (Admin)**:

```powershell
usbipd list
# find your webcam, e.g. "4-1  Logi C270 HD WebCam  Not shared"

usbipd bind --busid 4-1
usbipd attach --wsl --busid 4-1
```

Back in **WSL**:

```bash
ls -l /dev/video*
# expect /dev/video0 (and maybe /dev/video1)
sudo usermod -aG video $USER
newgrp video
```

### 3) Start the camera publisher

**Option A (recommended):** `v4l2_camera` (publishes `camera_info`)

```bash
source /opt/ros/humble/setup.bash
ros2 run v4l2_camera v4l2_camera_node --ros-args \
  -p video_device:=/dev/video0 \
  -p image_size:="[640,480]" \
  -r image_raw:=/webcam/image_raw \
  -r camera_info:=/webcam/camera_info
```

> If you want a target 30 FPS and your version needs explicit fields:
>
> ```
> -p time_per_frame.numerator:=1 -p time_per_frame.denominator:=30
> ```

**Option B:** use the included **`webcam_pub.py`** (approximate intrinsics)

```bash
source ~/ros2_ws/install/setup.bash
ros2 run aruco_box_graph webcam_pub --ros-args \
  -p device:=0 -p width:=640 -p height:=480 -p fps:=30
```

This publishes directly to `/camera/image_raw` and `/camera/camera_info`.

### 4) Launch the ArUco Box Graph node

* If you chose **Option A** (`/webcam` namespace):

  ```bash
  source ~/ros2_ws/install/setup.bash
  ros2 launch aruco_box_graph aruco_box_graph.launch.py camera_ns:=/webcam
  ```

* If you chose **Option B** (publishes `/camera/*` already):

  ```bash
  source ~/ros2_ws/install/setup.bash
  ros2 launch aruco_box_graph aruco_box_graph.launch.py
  ```

### 5) Visualize (RViz)

```bash
rviz2 -d $(ros2 pkg prefix aruco_box_graph)/share/aruco_box_graph/rviz/aruco_graph.rviz
```

* Displays:

  * MarkerArray `/aruco/graph`
  * Image `/aruco/debug_image`
  * TF (Fixed Frame: `camera_link`)

---

## Parameters (`config/node.yaml`)

```yaml
aruco_box_graph:
  ros__parameters:
    dictionary: DICT_4X4_50           # OpenCV ArUco dict
    detection_resize_width: 960       # 0 = no resize
    min_marker_size_px: 12.0          # perimeter threshold
    marker_length_m: 0.060            # default marker side (m)
    boxes_yaml_path: ""               # optional absolute path to boxes.yaml
    fusion_mode: "group_by_ids"       # or "known_faces"
    graph_mode: "nearest_k"           # or "distance_thresh"
    k: 1
    distance_thresh_m: 1.0
    debug_view: true
```

### `config/boxes.yaml` (examples)

* **Empty** (treat each marker as its own “box”):

  ```yaml
  boxes: {}
  ```

* **Group markers into boxes**:

  ```yaml
  boxes:
    1:
      ids: [12, 34, 56]
      marker_length_m: 0.060
    2:
      ids: [78, 90]
      marker_length_m: 0.060
  ```

* **Known faces** (per‑face transform in the box frame):

  ```yaml
  boxes:
    1:
      faces:
        - id: 12
          t_xyz: [0.000, 0.000, 0.030]
          r_rodrigues: [0.000, 0.000, 0.000]
        - id: 34
          t_xyz: [0.060, 0.000, 0.030]
          r_rodrigues: [0.000, 1.5708, 0.000]
      marker_length_m: 0.060
  ```

> If you use `boxes_yaml_path`, set it to an **absolute path** or place `boxes.yaml` in the package share and reference it from the launch file as done here.

---

## ROS 2 Commands (handy)

```bash
# list relevant topics
ros2 topic list | grep -E "camera|webcam|aruco"

# see frames per second
ros2 topic hz /webcam/image_raw

# inspect detections
ros2 topic echo /aruco/box_ids
ros2 topic echo /aruco/box_poses

# tweak params live
ros2 param set /aruco_box_graph detection_resize_width 640
ros2 param set /aruco_box_graph debug_view false
ros2 param set /aruco_box_graph graph_mode distance_thresh
ros2 param set /aruco_box_graph distance_thresh_m 1.2
```

---

## Troubleshooting

* **No detections; debug image empty**

  * Ensure lighting/marker size; print **DICT\_4X4\_50** markers (e.g., 60 mm).
  * Check `dictionary` matches printed markers.

* **Launch warning: “Parameter file path is not a file”**

  * The launch file now resolves `node.yaml` via `get_package_share_directory`. Rebuild:

    ```bash
    colcon build --symlink-install
    source install/setup.bash
    ```

* **Camera opens but no `camera_info`**

  * Prefer `v4l2_camera` (publishes `camera_info`) or calibrate your camera.

* **3D poses look wrong**

  * `marker_length_m` must match your printed marker size (meters).
  * Do a real camera calibration and provide accurate intrinsics.

* **WSL: `/dev/video0` missing**

  * Re‑attach from Windows:

    ```powershell
    usbipd list
    usbipd bind --busid <BUSID>
    usbipd attach --wsl --busid <BUSID>
    ```
  * Close Windows apps using the camera.

---

## Camera Calibration (optional but recommended)

```bash
sudo apt install -y ros-humble-camera-calibration
ros2 run camera_calibration cameracalibrator \
  --size 8x6 --square 0.024 \
  --camera_name webcam \
  --ros-args -r image:=/webcam/image_raw -r camera:=/webcam
```

Save the calibration and configure your camera node to publish those intrinsics.

---

## License

MIT (see `package.xml`)

---

# Aruco-Box-Graph
