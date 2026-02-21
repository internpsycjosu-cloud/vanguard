# Final Commands

```bash
cd ~/sahaya
./scripts/run_all_minimal.sh
```

```bash
cd ~/sahaya
./scripts/check_mapping_live.sh
```

```bash
cd ~/sahaya
./scripts/stop_slam_stack.sh
```

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /scan --once
```

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic echo /map --once
```

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/sahaya_map
```

```bash
cd ~/sahaya
source .venv/bin/activate
python3 pi/human_follow_serial.py --stdout-cmd --source 0 --show | ./sahaya_pi
```
