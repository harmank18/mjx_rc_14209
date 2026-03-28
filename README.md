# MJX RC 14209 — ROS2 Workspace

## Workspace Structure
```
mjx_ws/
└── src/
    ├── mjx_description/     # URDF — robot model + LiDAR mount
    ├── mjx_bringup/         # Launch files, configs, odometry node
    ├── sop_mapper/          # Joystick axis mapper (manual drive)
    ├── serial_bridge/       # ROS2 → Arduino serial (manual drive)
    └── twist_bridge/        # Nav2 Twist → Arduino serial (autonomous)
```

## Setup (run once)

```bash
# 1. Copy this workspace to your home folder
cp -r mjx_ws ~/mjx_ws

# 2. Copy your nav2_params.yaml into config
cp /opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml \
   ~/mjx_ws/src/mjx_bringup/config/nav2_params.yaml

# 3. Build
cd ~/mjx_ws
colcon build
source install/setup.bash

# 4. Add to .bashrc so it loads every terminal
echo 'source ~/mjx_ws/install/setup.bash' >> ~/.bashrc
```

## Running

### Manual joystick drive (current phase)
```bash
ros2 launch mjx_bringup mjx_bringup.launch.py use_nav2:=false
```

### Autonomous SLAM + Nav2 (once LiDAR arrives)
```bash
# On Jetson
ros2 launch mjx_bringup mjx_bringup.launch.py

# On laptop (to see RViz2)
ros2 launch mjx_bringup mjx_bringup.launch.py use_rviz:=true use_nav2:=false
```

## Tuning constants (per file)

| File | Constant | What it does |
|------|----------|-------------|
| `mjx_odometry.py` | `MAX_SPEED_MS` | Top speed at throttle=50 |
| `mjx_odometry.py` | `WHEELBASE` | Front to rear axle distance |
| `twist_bridge.py` | `MAX_LINEAR` | Max m/s Nav2 will command |
| `twist_bridge.py` | `MAX_ANGULAR` | Max rad/s Nav2 will command |
| `slam_toolbox_params.yaml` | `resolution` | Map detail (lower = finer) |
| `nav2_params.yaml` | `max_vel_x` | Nav2 max forward speed |

## YDLiDAR G2 Driver (install once, no sensor needed)
```bash
cd ~/ros2_ws/src
git clone https://github.com/YDLIDAR/YDLidar-SDK.git
cd YDLidar-SDK && mkdir build && cd build
cmake .. && make && sudo make install
cd ~/ros2_ws/src
git clone https://github.com/YDLIDAR/ydlidar_ros2_driver.git
cd ~/ros2_ws
colcon build --packages-select ydlidar_ros2_driver
```
