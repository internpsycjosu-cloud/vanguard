https://youtu.be/TupK4tXge-0
# VANGUARD Robot (Raspberry Pi + PCA9685 + LiDAR)

Pi-native quadruped control with:
- PCA9685 servo driver (`src/Pca9685.cpp`)
- 12-DOF IK gait controller (`src/Vanguard.cpp`)
- Human-follow command pipeline (`pi/human_follow_serial.py`)
- Basic robot URDF (`urdf/vanguard_basic.urdf`)
- YDLIDAR + SLAM workflow (ROS 2 Jazzy)

## 1) Hardware

### Servo + PCA9685
- Pi `3.3V` -> PCA `VCC`
- Pi `GND` -> PCA `GND`
- Pi `SDA/SCL` -> PCA `SDA/SCL`
- External servo PSU `+` -> PCA `V+`
- External servo PSU `-` -> PCA `GND`
- Common ground is required (Pi + PSU + PCA)

### Servo channels used
Mapped in `src/Vanguard.cpp`:
- `0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14`

## 2) Build Robot Control

```bash
cd ~/vanguard
sudo apt update
sudo apt install -y build-essential
make
```

Binary output:
- `./vanguard_pi`

## 3) Human Follow (YOLO -> gait commands)

Create Python venv and install deps:

```bash
cd ~/vanguard
python3 -m venv .venv
source .venv/bin/activate
pip install --upgrade pip
pip install ultralytics pyserial opencv-python
```

Run human-follow pipeline:

```bash
source .venv/bin/activate
python3 pi/human_follow_serial.py --stdout-cmd --source 0 --show | ./vanguard_pi
```

Behavior config:
- `config/human_follow.yaml`
- Set LiDAR obstacle override mode with:
  - `obstacle.mode: off`
  - `obstacle.mode: on`

Command mapping:
- `f` forward
- `l` turn left
- `r` turn right
- `s` stop

## 4) LiDAR + SLAM (ROS 2 Jazzy)

Install ROS 2 Jazzy and tools (if not already installed), then:

```bash
sudo apt update
sudo apt install -y ros-jazzy-slam-toolbox ros-jazzy-rviz2 ros-jazzy-robot-state-publisher ros-jazzy-tf2-tools ros-jazzy-nav2-map-server
```

Build YDLIDAR workspace:

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/YDLIDAR/ydlidar_ros2_driver.git
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source ~/ros2_ws/install/setup.bash
```

### YDLIDAR Tmini Plus
Use the project-tuned config files:
- `config/ydlidar_tmini.yaml`
- `slam_no_odom.yaml`
- `rviz/slam.rviz`

Notes:
- Uses `slam_toolbox` online async mode (better when CPU cannot keep up with every scan).
- Uses `restamp_tf: true` and a larger scan queue to reduce TF extrapolation/backlog issues.

Start full mapping stack (LiDAR + TF + SLAM + RViz):

```bash
cd ~/vanguard
./scripts/run_all_minimal.sh
```

Stop full stack:

```bash
cd ~/vanguard
./scripts/stop_slam_stack.sh
```

Check live mapping health:

```bash
cd ~/vanguard
./scripts/check_mapping_live.sh
```

Save map:

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/vanguard_map
```

## 5) Troubleshooting

### `./vanguard_pi: No such file or directory`
Run `make` in `~/vanguard`.

### `ModuleNotFoundError: ultralytics`
Activate venv and install:
- `pip install ultralytics`

### LiDAR checksum errors
Usually wrong model params/baud settings:
- use `config/ydlidar_tmini.yaml`
- verify detected port in launcher output (`Using LiDAR port: ...`)
- confirm USB cable/power is stable

### RViz says `Frame [map] does not exist`
- `slam_toolbox` is not running or failed to publish `map`.
- Restart with `./scripts/run_all_minimal.sh`.
- Verify:
  - `ros2 node list | grep slam_toolbox`
  - `ros2 topic echo /map --once`

### RViz shows no scan/map
- Confirm LiDAR data:
  - `ros2 topic echo /scan --once`
- Confirm static TF:
  - `ros2 run tf2_ros tf2_echo base_link laser_frame`

### Map updates only near first position
- Run health check: `./scripts/check_mapping_live.sh`
- Keep LiDAR level while walking (avoid tilt).
- Move slowly and pause briefly every 1-2 meters.
- Prefer paths near walls/furniture (strong features).

### Serial permission errors
```bash
sudo usermod -aG dialout $USER
```
Re-login after running this.
