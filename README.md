# MAQs — Unitree Go2 EDU

Control interface (`webserver/`) + two-stage vision (`maq-volume/src/maq_vision/`).

---

## First-Time Setup (WSL2)

1. Install vision packages:
   ```bash
   pip install onnxruntime ultralytics opencv-python
   ```
2. Download the 4 `.onnx` models from [models/README.md](maq-volume/src/maq_vision/models/README.md) into `maq-volume/src/maq_vision/models/`.
3. Build `maq_vision`:
   ```bash
   cd ~/MAQs/maq-volume
   source /opt/ros/humble/setup.bash
   colcon build --packages-select maq_vision --symlink-install
   ```

---

## Run on the Real Go2

1. **Start camera on the Go2 Jetson (SSH, password `123`):**
   ```bash
   ssh unitree@192.168.123.18
   python3 ~/go2_camera_pub.py
   ```
2. **Start UI + Vision in 1 WSL2 terminal:**
   ```bash
   cd ~/MAQs/webserver
   bash start.sh real
   ```
3. Open **`http://127.0.0.1:8000`** in Chrome and toggle **YOLO / Hazmat / Acuity / Gauge / QR / AprilTag** on.

### Other Modes
- **UI preview (no robot):** `bash start.sh demo`
- **Gazebo simulation:** `bash start.sh sim`
- **Vision only (no UI):**
  ```bash
  source ~/MAQs/maq-volume/.sdk_go2
  ros2 launch maq_vision vision.launch.py
  ```

---

## How Vision Is Structured

- **Stage 1 (`yolo11n_v2.onnx`):** Detects 12 RoboCup objects on `/camera/image_raw`.
- **Stage 2 (ViTs on cropped boxes):** When YOLO detects `hazmat_label`, `acuity_target`, or `pressure_gauge`, it crops that box and runs `HazmatViT`, `AcuityViT`, or `GaugeViT` automatically.
- **Outputs:** `/maq_vision/detections` (JSON) and `/maq_vision/annotated_image` (video overlay).

For full details, see [webserver/README.md](webserver/README.md) and [maq-volume/src/maq_vision/README.md](maq-volume/src/maq_vision/README.md).
