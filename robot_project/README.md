# Autonomous Service Mobile Robot — ROS 2 Workspace

Graduation thesis project. A differential-drive indoor service (waiter) robot
that builds a map of its environment with SLAM and is being brought up for
autonomous navigation with Nav2. Real hardware, not simulation.

> **Note on these files:** this package set is a faithful reconstruction of the
> project's verified design, calibration constants, and key bug-fixes. Use it as
> accurate thesis documentation. The exact line-by-line source on the robot's Pi
> may differ in minor details.

---

## 1. Hardware

| Component | Spec |
|---|---|
| Compute | Raspberry Pi 5, Ubuntu 24.04.4 LTS, ROS 2 Jazzy. Hostname `robo-desktop` |
| Chassis | 70 cm circular aluminium, radius 0.35 m, two-tier deck |
| Motors | 2× hoverboard hub motors, **mirror-mounted**, 254 mm wheels (r = 0.127 m), track 0.531 m |
| Motor controller | Hoverboard STM32 mainboard, EmanuelFeru FOC firmware (VARIANT_USART, FOC, SPEED mode, 115200 baud) |
| LiDAR | RPLIDAR A1M8, mounted 30.5 cm forward, 42 cm height, frame `laser` |
| USB-serial (motor) | FTDI FT232 (0403:6001) → udev symlink `/dev/hoverboard` |
| LiDAR bridge | Silicon Labs CP210x (10c4:ea60) → udev symlink `/dev/rplidar` |
| Battery | ~36 V Li-ion pack (measured ~40 V healthy) |

No IMU, camera, or external encoders — odometry comes solely from the
hoverboard hall-sensor feedback. An ESP32 + ultrasonic safety layer is planned
future work.

---

## 2. Workspace layout

```
ros2_ws/src/
├── hoverboard_driver/        # motor driver + odometry (ament_python)
│   └── hoverboard_driver/hoverboard_node.py
├── robot_description/        # URDF (ament_cmake)
│   └── urdf/robot.urdf
└── robot_nav2_config/        # launch + config (ament_cmake)
    ├── launch/bringup.launch.py
    ├── launch/navigation.launch.py
    ├── launch/localization.launch.py
    └── config/laser_filter.yaml
        config/mapper_params_online_async.yaml
```

---

## 3. Calibration constants (geometry-derived, verified)

| Constant | Value | Meaning |
|---|---|---|
| `cmd_scale` | 75.19 | command units per m/s |
| `fb_scale` | 0.013299 | m/s per raw feedback unit |
| `wheel_radius` | 0.127 m | 254 mm diameter |
| `wheel_separation` | 0.531 m | track width (axles at y = ±0.2655 m) |

Both scale constants derive from the 0.798 m wheel circumference (π × 0.254 m).

---

## 4. Data flow

```
RPLIDAR ─▶ sllidar_node ─▶ /scan_raw ─▶ scan_to_scan_filter_chain ─▶ /scan ─▶ slam_toolbox ─▶ /map
Hoverboard ◀▶ hoverboard_node ─▶ /odom + TF(odom→base_footprint)        ▲
robot_state_publisher ─▶ static TF (base_footprint→base_link→laser) ────┘
```

TF tree: `map → odom → base_footprint → base_link → {left_wheel, right_wheel, laser}`

---

## 5. Key engineering fixes (thesis highlights)

1. **Mirror-mount odometry sign.** Left feedback reads opposite sign of right.
   Odometry negates the LEFT channel only: `v_left = -sl * fb_scale`,
   `v_right = sr * fb_scale`. Without this, driving straight reported a phantom
   rotation.

2. **TF two-parents fix.** The driver originally published `odom → base_link`
   while robot_state_publisher published `base_footprint → base_link`, giving
   `base_link` two parents (a TF2 violation) and breaking SLAM with
   "Failed to compute odom pose". Fixed by publishing `odom → base_footprint`.

3. **Massless base_footprint root.** KDL forbids inertia on the root link, so
   a massless `base_footprint` is the URDF root and all mass sits on base_link.

4. **LiDAR self-occlusion filter.** Two frame posts at ~0.35 m were detected as
   obstacles. A `laser_filters` range filter drops returns below 0.40 m;
   sllidar publishes `/scan_raw`, the filter republishes clean `/scan` so both
   SLAM and Nav2 get clean data.

5. **SLAM launch argument.** `online_async_launch.py` requires
   `slam_params_file:=` (not `params_file:=`); a wrong name is silently ignored
   and SLAM falls back to defaults.

6. **Command-mixing inversion bug.** Applying motor inversion to per-wheel rim
   speeds BEFORE the speed/steer mix cancelled forward motion
   (speed = (cmd + (−cmd))/2 = 0). Fixed by keeping both inversion params False
   so the firmware's own mixing handles signs.

7. **Environment contamination.** Renaming the home directory
   (`/home/michael` → `/home/Robo`) left stale paths baked into the compiled
   workspace, silently breaking the build. A full clean `colcon build` after
   any path/name change is required.

8. **Cross-machine discovery.** Multicast DDS discovery between the Pi and
   laptop failed on the home network. Both machines switched to CycloneDDS with
   explicit unicast peers (see `config/cyclonedds_*.xml`).

---

## 6. Operating procedure

### Build
```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
```

### CycloneDDS (both machines, in ~/.bashrc)
```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file:///home/Robo/cyclonedds.xml   # laptop: /home/yousef/...
```

### Bring-up (one command, 5 core nodes)
```bash
ros2 launch robot_nav2_config bringup.launch.py
```

### SLAM mapping
```bash
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:=/home/Robo/ros2_ws/src/robot_nav2_config/config/mapper_params_online_async.yaml \
  use_sim_time:=false
```

### Drive (teleop, on the laptop)
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### Save a map
```bash
mkdir -p ~/maps
ros2 run nav2_map_server map_saver_cli -f ~/maps/NAME
```

### Navigate a saved map later
```bash
ros2 launch robot_nav2_config localization.launch.py map:=/home/Robo/maps/NAME.yaml
ros2 launch robot_nav2_config navigation.launch.py
```

---

## 7. Safety rules (learned the hard way)

- **Never `kill -9` the hoverboard driver.** It skips the clean-shutdown
  zero-frame sequence and can trip the firmware UART watchdog into a safety
  lockout (board beeps, ignores commands). Use Ctrl+C or `kill -2` (SIGINT).
- **Both motors must be connected** before powering the board — the firmware's
  OR-logic diagnostics fail silently with only one motor.
- **Never connect ST-Link 3.3 V and battery simultaneously** when flashing.
- **Drive only in short supervised bursts** (1–2 s); the 2D LiDAR cannot see
  obstacles below its 42 cm plane.

---

## 8. Status

- SLAM mapping pipeline verified (clean map produced).
- Odometry, TF tree, LiDAR filtering, CycloneDDS networking all working.
- Driver command-mixing bug fixed.
- Immediate next milestone: first Nav2 autonomous goal.
- Future work: ESP32 hardware E-stop + ultrasonic low-obstacle layer;
  IMU + robot_localization EKF for heading under wheel slip.
