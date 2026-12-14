# ROS 2 LiDAR robot

ROS 2 software for a Raspberry Pi robot with an LD19 LiDAR on a 4WD TT-motor chassis.
Target distro: Humble or Jazzy.

## Layout

This is a multi-package repo. Each top-level folder is one ROS 2 package.

```
.
├── my_robot_slam/            # slam_toolbox config + launch (online async mapping)
│   ├── config/mapper_params_online_async.yaml
│   ├── launch/slam.launch.py
│   ├── maps/                 # saved maps go here
│   ├── CMakeLists.txt
│   └── package.xml
├── my_robot_viz/             # browser test tools (Python): LiDAR viewer + odometry test bench
│   ├── my_robot_viz/scan_web_server.py
│   ├── my_robot_viz/odom_test_server.py
│   ├── web/index.html        # LiDAR page
│   ├── web/odom.html         # odometry page
│   ├── launch/lidar_viz.launch.py
│   ├── launch/robot_test.launch.py   # pick test:=lidar|odom|both
│   ├── package.xml
│   └── setup.py
└── README.md
```

## Build and run (on the Pi)

Clone this repo into `~/ros2_ws/src/`, then:

```bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
ros2 launch my_robot_slam slam.launch.py
```

SLAM waits for a `/scan` topic (LiDAR driver) and an `odom -> base_footprint` TF
(odometry). Neither exists yet; both come in later phases, so for now the SLAM
node starts but produces no map.

To try different SLAM parameters without rebuilding, point the launch file at
another YAML (copy `config/mapper_params_online_async.yaml` as a starting point):

```bash
ros2 launch my_robot_slam slam.launch.py slam_params_file:=$HOME/my_params.yaml
```

### Saving a map

While mapping runs, save the current map from a second terminal. Run it from
`my_robot_slam/maps/` so the files land in the repo's maps folder:

```bash
cd ~/ros2_ws/src/<this-repo>/my_robot_slam/maps
# Serialized pose graph (.posegraph + .data): lets slam_toolbox continue or localize later
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$PWD/my_map'}"
# Occupancy grid image (.pgm + .yaml) for Nav2
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap "{name: {data: '$PWD/my_map'}}"
```

To continue or localize against a saved map, set `map_file_name` (without
extension) and `mode` in the params file, then rebuild or pass it with
`slam_params_file:=`.

## LiDAR viewer

`my_robot_viz` shows the live `/scan` in a web browser. The Pi serves the page,
so you can watch it from a laptop or phone on the same network.

One-time setup on the Pi (LD19 driver + serial port access):

```bash
cd ~/ros2_ws/src
git clone https://github.com/ldrobotSensorTeam/ldlidar_stl_ros2.git
sudo usermod -aG dialout $USER   # then log out and back in
```

Build as above, then start the driver and the viewer together:

```bash
ros2 launch my_robot_viz lidar_viz.launch.py start_driver:=true
```

Open `http://<pi-ip>:8080` in a browser (find the IP with `hostname -I`).
The robot is in the centre, facing up. Scroll or pinch to zoom; the red circle
marks the closest obstacle.

Launch arguments:

| Argument | Default | Meaning |
|---|---|---|
| `start_driver` | `false` | Also start the LD19 driver. Leave `false` if `/scan` is already published. |
| `serial_port` | `/dev/ttyUSB0` | LD19 serial device (check with `ls /dev/ttyUSB*`). |
| `scan_topic` | `/scan` | Topic the driver publishes and the viewer shows. |
| `web_port` | `8080` | Port of the web page. |

The page has no password: anyone on the same network can view it.

## Choosing a test tool: LiDAR or odometry

`robot_test.launch.py` starts one or both browser test tools:

```bash
ros2 launch my_robot_viz robot_test.launch.py test:=lidar   # LiDAR viewer only     (port 8080)
ros2 launch my_robot_viz robot_test.launch.py test:=odom    # odometry test only    (port 8081)
ros2 launch my_robot_viz robot_test.launch.py test:=both    # both (default)
```

Each tool has its own page and port, so `both` gives you two tabs. The Pi is
headless, so reach the pages through an SSH tunnel from the laptop (PowerShell):

```powershell
ssh -L 8080:127.0.0.1:8080 -L 8081:127.0.0.1:8081 <user>@<pi-ip>
```

Then open `http://127.0.0.1:8080` (LiDAR) and `http://127.0.0.1:8081` (odometry).
All LiDAR arguments from the table above work here too; `web_port` is called
`lidar_port` in this launch file.

## Odometry test bench

The odometry page watches `nav_msgs/Odometry` on `/odom` and can run test
moves by publishing `geometry_msgs/Twist` on `/cmd_vel`:

| Test | Amount | Speed |
|---|---|---|
| Drive straight | metres (negative = backwards) | m/s |
| Rotate in place | degrees (positive = left/CCW) | °/s |
| Spin wheels | wheel revolutions, both forward or opposite | rev/s |

"Stop when" picks how a move ends:
- **odometry reaches target** (closed loop): the robot stops when `/odom` says
  it has gone far enough. Use this for calibration.
- **time is up** (open loop): the robot runs for distance ÷ speed seconds.
  The error column then shows how well the motors follow the command.

The page shows the driven path (odom frame, start direction up), live x / y /
yaw / v / ω, a commanded-vs-measured speed chart, and a results table.
**Export CSV** saves every sample.

Arguments (in addition to `test`):

| Argument | Default | Meaning |
|---|---|---|
| `allow_motion` | `false` | Must be `true` for tests to drive the robot. Off = view only. |
| `fake_odom` | `false` | Simulate `/odom` from the commands. Try the page without a motor driver. Don't use it while a real driver publishes `/odom`. |
| `odom_topic` | `/odom` | Odometry topic. |
| `cmd_vel_topic` | `/cmd_vel` | Velocity command topic. |
| `wheel_radius` | `0.0325` | Wheel radius in m (65 mm TT wheel); used to turn revolutions into distance. |
| `wheel_separation` | `0.14` | Left-right wheel distance in m. |
| `odom_port` | `8081` | Port of the odometry page. |

Safety: speeds are capped (0.3 m/s, 1.5 rad/s), each move is limited to 30 s,
and the robot stops on **STOP** / Esc, when odometry stops arriving, or when the
last page tab closes. Anyone on the network who can reach the page can drive
the robot while `allow_motion:=true`, so keep it off when you're not testing.

Try it without hardware:

```bash
ros2 launch my_robot_viz robot_test.launch.py test:=odom fake_odom:=true
```

### Calibrating odometry

The odometry driver (a later phase) turns encoder ticks into `/odom` using its
own `wheel_radius` and `wheel_separation`. To calibrate them:

1. Run **Drive straight**, 1 m, stop on odometry. Measure the real distance
   with a tape and type it in **Real**. Copy the suggested `wheel_radius`
   into the driver. Repeat until the error is small.
2. Then run **Rotate in place**, 360°. Judge the real angle (e.g. a tape line
   on the floor and on the robot), and type it in. Copy the suggested
   `wheel_separation`.

On a 4-wheel skid-steer chassis, the calibrated `wheel_separation` is usually
noticeably larger than the measured distance between the wheels. That is
normal: the wheels slip sideways while turning.

## Motor test

`my_robot_base` holds the motor hardware code: `hardware.py` (TB6612FNG driver
and quadrature encoder classes, using `lgpio` so it works on a Pi 4 and a Pi 5)
and the bench test `motor_test`.

| Side | Driver channel | PWM | IN1 / IN2 | Encoder A / B |
|---|---|---|---|---|
| left | A | GPIO12 | GPIO5 / GPIO6 | GPIO17 / GPIO27 |
| right | B | GPIO13 | GPIO20 / GPIO21 | GPIO23 / GPIO24 |

STBY is GPIO22. The encoders are powered from 3.3 V.

One-time setup on the Pi:

```bash
sudo apt install python3-lgpio     # Ubuntu 22.04: pip install lgpio
ls -l /dev/gpiochip*               # your user must be able to open these
```

**Lift the wheels off the table**, then run (no build needed):

```bash
cd ~/ros2_ws/src/<this-repo>/my_robot_base
python3 -m my_robot_base.motor_test                    # both sides together, 25 % duty, 3 s each way
python3 -m my_robot_base.motor_test --side right       # one side only
python3 -m my_robot_base.motor_test --duty 30 --seconds 5
```

After `colcon build` the same test is `ros2 run my_robot_base motor_test`.
It spins forward, then reverse, printing encoder counts per side at 5 Hz. The
summary shows, per side, the counts and which sign the forward command gives,
and with both sides the speed difference between them. Which way is "forward"
for each side is decided when the robot is assembled. Duty is capped at 60 %.
Ctrl+C, SIGTERM, a dropped SSH session or an error all leave the driver safe:
PWM 0, all IN pins LOW, STBY LOW.

### Measuring counts per wheel revolution

The motors stay off in `--hand` mode. Put a tape mark on the wheel, turn it
forward by hand exactly 10 turns, then press Ctrl+C:

```bash
python3 -m my_robot_base.motor_test --side left --hand --turns 10
```

The result is counts per wheel turn with x4 decoding (every edge on A and B).
The odometry node will need this number. The left side measured about 584.

### Checking an encoder's wiring

If an encoder gives no counts, `--raw` polls its pins directly (motors off)
and reports whether A and B change while you turn the wheel slowly:

```bash
python3 -m my_robot_base.motor_test --side right --raw      # 15 s; add a number for longer
```

## Base driver (ROS 2)

`base_driver` drives both sides from `/cmd_vel` (`geometry_msgs/Twist`) and
publishes encoder odometry on `/odom` plus the `odom -> base_footprint` TF.
`base.launch.py` also publishes the static `base_footprint -> base_laser` TF
for the LiDAR, so slam_toolbox gets the full tree:
`map -> odom -> base_footprint -> base_laser`.

```bash
cd ~/ros2_ws && colcon build --packages-select my_robot_base && source install/setup.bash
ros2 launch my_robot_base base.launch.py
# LiDAR not at the wheel centre? Give its offset (m, rad):
ros2 launch my_robot_base base.launch.py laser_x:=0.05 laser_z:=0.10 laser_yaw:=0.0
```

All tunables are in `config/base_params.yaml` (wheel size, counts per turn,
direction settings, speed caps, PI gains). Safety: the robot stops 0.5 s after
the last `/cmd_vel`, speeds are capped at 0.3 m/s and 1.5 rad/s, wheels ramp at
0.5 m/s², duty is capped at 60 %, and a wheel that turns against its command
for 0.5 s (wrong `*_invert` setting) stops both motors until the node restarts.
On exit the driver is left safe (PWM 0, IN pins LOW, STBY LOW).

Test it with the wheels lifted, then on the floor, from the odometry test page:

```bash
ros2 launch my_robot_viz robot_test.launch.py test:=odom allow_motion:=true
```

The `*_invert` defaults assume each wheel's "forward" from the bench tests is
the robot's forward. If the robot drives backwards when assembled, flip all
four `*_invert` values. If it spins in place on a straight command, flip both
`*_invert` values of one side.
