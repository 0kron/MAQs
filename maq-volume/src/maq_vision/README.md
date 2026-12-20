# `maq_vision` — Unitree Go2 Computer Vision Package

`maq_vision` is the unified ROS 2 Python perception **package** for the MAQs Unitree Go2 robot. It runs a single configurable **node** (`maq_vision_node`) that works identically on both the **real Unitree Go2** and the **Gazebo Fortress simulation**, and lets you **switch inference models ON/OFF live at runtime** without restarting the node.

---

## 1. Package & Models Layout

```text
maq-volume/src/maq_vision/
├── launch/
│   └── vision.launch.py           # Launch file (supports real Go2 & Gazebo)
├── maq_vision/
│   ├── vision_node.py             # Main ROS 2 node (runtime model switching)
│   └── vit_classifier.py          # ONNX Runtime wrapper for ViT classifiers
├── models/                        # All trained weights live here (*.onnx/*.pt gitignored)
│   ├── acuity_vit/
│   │   ├── acuity_vit_best.onnx   # (download from Drive)
│   │   └── labels.json            # (tracked in Git)
│   ├── hazmat_vit/
│   │   ├── hazmat_vit_best.onnx   # (download from Drive)
│   │   └── labels.json            # (tracked in Git)
│   ├── gauge_vit/
│   │   └── gauge_vit_best.onnx    # (download from Drive)
│   ├── yolo/
│   │   └── best.pt                # (place your trained YOLO weights here)
│   └── README.md                  # Direct Google Drive links for model weights
├── package.xml
├── setup.py
└── README.md
```

### ROS 2 Topics
| Direction | Topic | Type | Description |
| :--- | :--- | :--- | :--- |
| **Subscribes** | `/camera/image_raw` *(default)* | `sensor_msgs/msg/Image` | Front camera feed (set `image_topic:=/rgb_image` in Gazebo) |
| **Publishes** | `/maq_vision/detections` | `std_msgs/msg/String` | JSON list of live detections (`model`, `label`, `conf`, optional `bbox`) |
| **Publishes** | `/maq_vision/annotated_image` | `sensor_msgs/msg/Image` | Camera frame with bounding boxes & HUD labels drawn |

---

## 2. Step-by-Step Setup

### Step 1 — Install Python Dependencies
Make sure `onnxruntime` and `opencv-python` are installed (and `ultralytics` if you plan to enable YOLO):

```bash
pip install onnxruntime opencv-python
# Optional (only needed when enable_yolo:=true):
pip install ultralytics
```

### Step 2 — Download the Trained Model Weights
Large `.onnx` and `.pt` files are gitignored so the repo stays fast. Download the team's trained weights from Google Drive (links are in [`models/README.md`](models/README.md)) and place them in:
- `models/acuity_vit/acuity_vit_best.onnx`
- `models/hazmat_vit/hazmat_vit_best.onnx`
- `models/gauge_vit/gauge_vit_best.onnx`
- `models/yolo/best.pt` *(optional, for YOLO object detection)*

### Step 3 — Build & Source the Package
Always build from the **`maq-volume` workspace root** (never inside `src/`):

```bash
cd ~/MAQs/maq-volume
source /opt/ros/humble/setup.bash
colcon build --packages-select maq_vision --symlink-install
source install/setup.bash
```
*(Because of `--symlink-install`, future edits to `.py` files take effect immediately without rebuilding.)*

---

## 3. Running `maq_vision`

### Option A — On the Real Unitree Go2
Make sure `go2_robot_sdk` is publishing `/camera/image_raw`, then run:

```bash
source /opt/ros/humble/setup.bash
source ~/MAQs/maq-volume/install/setup.bash
ros2 launch maq_vision vision.launch.py
```

### Option B — In Gazebo Fortress Simulation
In **Terminal 1**, start the walking Go2 simulation:
```bash
source /opt/ros/humble/setup.bash
source ~/MAQs/go2_sim_ws/install/setup.bash
ros2 launch go2_gazebo_sim go2_launch.py
```

In **Terminal 2**, start `maq_vision` pointed at Gazebo's camera topic (`/rgb_image`):
```bash
source /opt/ros/humble/setup.bash
source ~/MAQs/maq-volume/install/setup.bash
ros2 launch maq_vision vision.launch.py image_topic:=/rgb_image
```

### Viewing Output (Both Real Go2 & Gazebo)
- **Live JSON detections:**
  ```bash
  ros2 topic echo /maq_vision/detections
  ```
- **Annotated video stream:**
  ```bash
  ros2 run rqt_image_view rqt_image_view
  ```
  Select **`/maq_vision/annotated_image`** from the dropdown.

---

## 4. Switching Models Live at Runtime

Models are **lazy-loaded** — they only load into RAM/GPU when enabled, so you can keep Jetson usage light and switch tasks on the fly during the competition (from terminal or from the `competition-interface` UI).

### Available Runtime Parameters
| Parameter | Type | Default | What It Controls |
| :--- | :--- | :--- | :--- |
| `enable_qr` | `bool` | `true` | OpenCV QR code decoder |
| `enable_apriltag` | `bool` | `false` | OpenCV AprilTag (`36h11`) detector |
| `enable_acuity_vit` | `bool` | `false` | Visual acuity ViT classifier (`acuity_vit_best.onnx`) |
| `enable_hazmat_vit` | `bool` | `false` | Hazmat sign ViT classifier (`hazmat_vit_best.onnx`) |
| `enable_gauge_vit` | `bool` | `false` | Pressure gauge ViT classifier (`gauge_vit_best.onnx`) |
| `enable_yolo` | `bool` | `false` | Ultralytics YOLO detector (`yolo_model_path`) |
| `yolo_model_path` | `string` | `models/yolo/best.pt` | Path to `.pt` or `.onnx` YOLO weights |
| `yolo_conf` | `float` | `0.45` | Minimum YOLO confidence threshold |
| `inference_hz` | `float` | `5.0` | Max inference rate (Hz) to protect Jetson CPU/GPU |
| `publish_annotated_image` | `bool` | `true` | Toggle `/maq_vision/annotated_image` overlay stream |

### Examples: Toggle Models While Running
```bash
# Switch to Hazmat classification + AprilTags
ros2 param set /maq_vision_node enable_hazmat_vit true
ros2 param set /maq_vision_node enable_apriltag true

# Turn off Hazmat and switch to Gauge reading
ros2 param set /maq_vision_node enable_hazmat_vit false
ros2 param set /maq_vision_node enable_gauge_vit true

# Enable YOLO with a custom weights file
ros2 param set /maq_vision_node yolo_model_path /home/mateo/MAQs/maq-volume/src/maq_vision/models/yolo/best.pt
ros2 param set /maq_vision_node enable_yolo true

# Check which models are currently enabled
ros2 param dump /maq_vision_node
```

---

## 5. Adding a New Model
1. Create a new subfolder under `models/<model_name>/` and place your `.onnx` + `labels.json` there (update `models/README.md` with its Google Drive link).
2. Add an `enable_<model_name>` parameter in `maq_vision/vision_node.py` inside `__init__`, `_sync_loaded_models`, and `image_callback`.
3. No rebuild needed if `vision_node.py` is symlink-installed — just restart the node!
