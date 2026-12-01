# Autonomous UAV 3D Visual Target Tracking (ROS 2 Humble + PX4 + YOLOv8)

Production-grade ROS 2 autonomous aerial tracking system capable of detecting, locking onto, and following ground targets (`person`, `car`) in 3D space under turbulent wind disturbances.

## System Architecture

- **`drone_interfaces` (CMake / IDL):** Custom `TargetDetection.msg` encapsulating normalized 2D tracking errors, confidence score, and fused 3D metric distance.
- **`drone_perception` (Python / PyTorch GPU / YOLOv8):**
  - Runs **YOLOv8n** (`imgsz=320`) on NVIDIA GPU for low-latency object detection.
  - **Spatial Nearest-Neighbor Target Lock:** Acquires the highest-confidence target and maintains lock across frames by minimizing horizontal angular displacement, preventing target jumping in multi-object scenes.
  - **RGB-D Sensor Fusion:** Extracts median target distance in meters from the central ROI of `/camera/camera/depth/image_raw`, filtering out `NaN`s and background outliers.
- **`drone_control` (C++17 / PX4 Offboard):**
  - Deterministic Finite State Machine (`TAKEOFF` -> `SEARCH` -> `TRACKING` -> `HOLD`).
  - Dual **PID Controllers** (Yaw rate & metric longitudinal distance) with **Anti-Windup** and **EMA low-pass filtering**.
  - Retains wind-compensation integral term across brief target occlusions and supports dynamic parameter tuning via `add_on_set_parameters_callback`.

## Quick Start

1. Build the workspace:
   `colcon build --packages-select drone_interfaces drone_perception drone_control --symlink-install`
2. Start MicroXRCE-DDS Agent & PX4 Gazebo SITL:
   `MicroXRCEAgent udp4 -p 8888`
   `make px4_sitl gazebo-classic_iris_depth_camera`
3. Launch the autonomous tracking mission:
   `ros2 launch drone_control tracking_mission.launch.py`

## Testing & Verification

- C++ Control & PID Tests: `colcon test --packages-select drone_control --event-handlers console_direct+`
- Python Perception & 3D Depth Tests: `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 pytest src/drone_perception/test/`

https://github.com/user-attachments/assets/4b026a9b-a95d-41f5-90af-47cecc40b8d1





## Performance & Benchmarks

Measured on **NVIDIA GeForce GTX 1650 (4 GB)** / Intel Core i5-10300H (ROS 2 Humble, PyTorch CUDA):

| Model & Resolution | Primary Use Case | Pure GPU Inference (100-frame avg) | End-to-End ROS 2 Node Rate (`ros2 topic hz`) |
| :--- | :--- | :---: | :---: |
| **YOLOv8n** (`320x320`) | Fast onboard tracking | `16.35 ms` (**61.2 FPS**) | **~50 FPS** (video stream) / `4–7 FPS` (Gazebo SITL) |
| **YOLOv8s** (`640x640`) | Distant aerial targets (ski/snowboard) | `30.73 ms` (**32.5 FPS**) | **~30 FPS** (real aerial video replay) |

- **3D Metric Distance Estimation:** Extracts median distance from the central ROI of `/camera/camera/depth/image_raw` to hold a configurable target standoff (`6.0 m`).
- **Target Lock Continuity:** `5-frame` (`~100 ms`) inertial `COASTING` hold-over eliminates bounding box flickering during snow spray and brief occlusions.



Demo 1 — Real-Time ROS 2 Detection & Inertial Coasting (~50 FPS on GTX 1650)


Demo 2 — Closed-Loop PID Telemetry HUD Overlay

https://github.com/user-attachments/assets/ddb9fef5-24c8-41c5-be9d-131ad3810190




