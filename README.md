# Unitree Go2-W Robotics Project

A personal learning project to program a [Unitree Go2-W](https://www.unitree.com/go2) wheeled quadruped robot using Python, the Unitree SDK, and ROS2. Built using a "build-first" approach — write real code on a real robot from day one.

---

## What This Project Does

- Connects to the Go2-W over Ethernet using DDS (Data Distribution Service)
- Reads live IMU data (accelerometer, gyroscope, orientation) from the robot
- Sends movement commands (stand up, stand down, walk)
- Streams and displays the front camera feed with real-time computer vision
- Publishes all sensor data as ROS2 topics for use by other nodes
- Runs everything with a single ROS2 launch command

---

## Project Structure

```
go2-workspace/
├── config/
│   └── robot.env           # Network config (IP, interface)
├── scripts/
│   ├── connect_test.py     # First connection test — reads sport mode state
│   ├── imu_live.py         # Live IMU dashboard + CSV logging
│   ├── sit_stand.py        # Send stand up / stand down commands
│   ├── walk_square.py      # Walk a square pattern autonomously
│   └── camera_view.py      # Camera feed with face + red object detection
├── src/
│   └── go2_connection.py   # Shared DDS channel initialization
├── ros2_ws/
│   └── src/go2_bridge/     # ROS2 package
│       ├── go2_bridge/
│       │   ├── imu_node.py     # Publishes IMU → /go2/imu, accepts commands on /go2/cmd
│       │   └── camera_node.py  # Publishes camera → /go2/camera, runs detection
│       └── launch/
│           └── robot.launch.py # Start all nodes with one command
└── requirements.txt
```

---

## Setup

### Requirements

- Ubuntu 24.04
- Python 3.12
- ROS2 Jazzy
- Unitree Go2-W connected via Ethernet

### 1. Clone and create virtual environment

```bash
git clone <repo-url> go2-workspace
cd go2-workspace
python3 -m venv venv
source venv/bin/activate
pip install -r requirements.txt
```

### 2. Fix CycloneDDS library conflict

Ubuntu 24.04 may have two incompatible CycloneDDS versions installed. Force the correct one:

```bash
echo 'export CYCLONEDDS_HOME=/usr/local' >> venv/bin/activate
```

This is already included in `venv/bin/activate` if you cloned this repo.

### 3. Configure network

Edit `config/robot.env`:

```
ROBOT_NETWORK_INTERFACE=eno1       # your ethernet interface
ROBOT_IP=192.168.123.161           # default Go2 IP
```

### 4. Install ROS2 Jazzy

```bash
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update && sudo apt install -y ros-jazzy-desktop python3-colcon-common-extensions ros-jazzy-cv-bridge
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
```

### 5. Build the ROS2 package

```bash
cd ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

### 6. Run everything

```bash
cd ros2_ws
source install/setup.bash
export PYTHONPATH=/path/to/go2-workspace/venv/lib/python3.12/site-packages:$PYTHONPATH
export CYCLONEDDS_HOME=/usr/local
ros2 launch go2_bridge robot.launch.py
```

---

## What Each Script Does

### `connect_test.py`
First test — subscribes to the robot's sport mode state topic and prints live position and velocity data. Confirms DDS connection is working.

### `imu_live.py`
Subscribes to `rt/lowstate` (always-on topic) and displays a live terminal dashboard of IMU data — accelerometer, gyroscope, and roll/pitch/yaw. Also logs everything to a timestamped CSV file.

### `sit_stand.py`
Uses `SportClient` to send `StandUp()` → `StandDown()` → `StandUp()` commands. First proof that commands reach the robot. Prints the return code for each command.

### `walk_square.py`
Uses `SportClient.Move(vx, vy, vyaw)` to walk a square pattern autonomously. Calls `BalanceStand()` first to put the robot in dynamic walk mode, then alternates forward movement and 90° turns.

### `camera_view.py`
Streams the front camera using `VideoClient.GetImageSample()`, applies white balance correction for the camera's warm tint, and runs two computer vision detectors simultaneously — face detection (OpenCV Haar cascade) and red object detection (HSV color segmentation).

---

## ROS2 Architecture

```
Robot Hardware
    │
    ├── rt/lowstate (DDS) ──→ imu_node ──→ /go2/imu  (sensor_msgs/Imu)
    │                                  ──→ /go2/cmd  (std_msgs/String) [subscribes]
    │
    └── VideoClient (RPC) ──→ camera_node ──→ /go2/camera (sensor_msgs/Image)
                                           ──→ OpenCV display window
```

All robot-specific SDK complexity is isolated in the two nodes. Any downstream node just subscribes to standard ROS2 topics.

---

## What I Learned

### Robot Communication
- **DDS (Data Distribution Service)** — the publish/subscribe middleware the Go2 uses internally. All sensor data and commands flow through named topics. Your code joins the same network.
- **Topics vs services** — topics are continuous streams (IMU at 500Hz), services are request/response (send a command, get a return code).
- **`rt/lowstate`** publishes regardless of robot mode. `rt/lf/sportmodestate` only publishes in sport mode.

### Python Concepts
- Classes and inheritance (ROS2 nodes extend `Node`)
- Callbacks — registering functions to be called when events happen
- NumPy vectorized operations on image arrays
- Environment variables and why they matter for library loading
- `try/except/finally` for graceful shutdown
- f-strings, context managers, dictionaries, loops

### Computer Vision
- **HSV color space** — better than RGB for color detection because hue is separated from brightness. Red wraps around in HSV (0° and 360° are both red) so two ranges are needed.
- **White balance** — cameras don't automatically correct for lighting color temperature the way human eyes do. Indoor warm lighting makes everything appear yellow/orange.
- **Haar cascades** — pre-trained OpenCV classifiers for face detection. Fast, no GPU needed, works in real time on a NUC.
- **Contour filtering** — removing noise by ignoring detections below a minimum area threshold.

### ROS2
- **Nodes** — single-purpose programs that communicate via topics
- **Topics** — named data streams any node can publish to or subscribe from
- **Launch files** — start multiple nodes with one command
- **cv_bridge** — converts between OpenCV image format and ROS2 `sensor_msgs/Image`
- Why ROS2 matters: decouples hardware from software. `imu_node` handles all Go2 SDK complexity once; everything else just subscribes to `/go2/imu`.

### Debugging
- CycloneDDS version conflicts and how `CYCLONEDDS_HOME` resolves them
- SDK return codes — `0` means accepted, anything else is a rejection
- The difference between a command being *sent* (code 0) and the robot actually *moving* (requires correct mode)
- White balance breaking color detection — solved by running detection on the raw frame before correction

---

## Hardware

- **Robot**: Unitree Go2-W (wheeled quadruped variant)
- **Computer**: Intel NUC 10 (Ubuntu 24.04)
- **Connection**: Ethernet, static IP via NetworkManager

---

## Dependencies

See `requirements.txt` for Python packages. Key ones:

| Package | Purpose |
|---|---|
| `unitree_sdk2py` | Unitree Go2 Python SDK |
| `cyclonedds` | DDS middleware (Python bindings) |
| `opencv-python` | Computer vision and camera display |
| `numpy` | Array operations for image processing |
| `rich` | Terminal dashboard for IMU live view |
| `python-dotenv` | Load config from `robot.env` |
