# Phase 01 Reference

## Step 3 — What each file does

### config/robot.env
Settings file. Two variables: which network port to use, and the robot's IP address.
Change `ROBOT_NETWORK_INTERFACE` if you switch between ethernet and WiFi.

### requirements.txt
Shopping list for Python packages. Run `pip install -r requirements.txt` and Python fetches everything the project needs.

| Package | Why |
|---|---|
| `unitree_sdk2py` | Unitree's SDK — subscribers, clients, message types |
| `cyclonedds` | DDS middleware the robot uses to communicate |
| `numpy` | Array math; SDK returns positions/velocities as arrays |
| `python-dotenv` | Reads robot.env into the environment |
| `rich` | Pretty terminal tables and colors |

### src/go2_connection.py
A module imported by every script. Call `init_channel()` once at startup before anything else.

It:
1. Reads the network interface and robot IP from robot.env
2. Builds a CycloneDDS XML config and writes it to `CYCLONEDDS_URI` **before** importing the SDK (workaround for a buffer overflow bug in the SDK)
3. Calls `ChannelFactoryInitialize(0)` to start the DDS communication layer

### scripts/connect_test.py
Subscribes to `rt/lf/sportmodestate` and prints a live table of position, velocity, and gait data.
Only updates when the robot is in sport mode (enable via the Unitree app).

### scripts/imu_live.py
Subscribes to `rt/lowstate` and prints accelerometer, gyroscope, and roll/pitch/yaw live.
Also logs every reading to `logs/imu_<timestamp>.csv`.
Works regardless of robot mode — always publishing.

---

## Step 5 — SDK capabilities

### What you can COMMAND

**Movement** via `SportClient`:
- Drive: `Move(vx, vy, vyaw)`, `StopMove()`
- Stand/sit: `StandUp()`, `StandDown()`, `Sit()`, `RiseSit()`, `BalanceStand()`
- Gaits: `StaticWalk()`, `TrotRun()`, `FreeWalk()`, `ClassicWalk()`, `EconomicGait()`
- Tricks: `FrontFlip()`, `BackFlip()`, `FrontJump()`, `HandStand()`
- Dances: `Dance1()`, `Dance2()`, `Hello()`, `Stretch()`, `Heart()`
- Body pose: `Euler(roll, pitch, yaw)`, `Pose()`, `SpeedLevel()`

**Navigation** via `ObstaclesAvoidClient`:
- Move to absolute or incremental position
- Toggle obstacle avoidance on/off

**UI** via `VuiClient`:
- Speaker volume, LED brightness

**Video** via `VideoClient`:
- Grab camera frames at 720p / 360p / 180p

### What you can READ

| Topic | Contents |
|---|---|
| `rt/lowstate` | IMU, all 20 joint angles/torques, foot forces, battery |
| `rt/lf/sportmodestate` | Position, velocity, gait type, obstacle ranges, foot positions |
| `rt/lidarstate` | Lidar health and point cloud metadata |
| `rt/uwbstate` | UWB positioning and heading |
| Battery (in lowstate) | Charge %, cell voltages, temperatures, cycle count |
| Motors (in lowstate) | Angle, velocity, torque, temperature per joint |
