# rafiqui_driver

The Rafiqui Python driver as its own ROS 2 package, to run on the robot computer
(Raspberry Pi) while MoveIt and RViz run on the PC.

```
rafiqui_driver/
├── rafiqui_driver/        robot.py, ros_driver.py, moveit_interface.py, joint_monitor.py
├── config/
│   ├── config.json            motors: IDs, models, offsets, serial port (/dev/ttyUSB0)
│   ├── moveit_joints.yaml     URDF joint -> motor map, MoveIt controllers
│   └── 99-rafiqui-usb.rules   udev rules for the U2D2 and the Hiwonder board
├── launch/
│   ├── driver.launch.py       driver only
│   └── moveit.launch.py       driver + MoveIt + RViz
├── urdf/rafiqui_v2.urdf       only used with description:=true
└── requirements.txt           pip packages (xarm, hidapi)
```

Two launch files:

| Launch | Starts | Needs |
|---|---|---|
| `driver.launch.py` | the driver only | ROS base packages |
| `moveit.launch.py` | driver + robot model + MoveIt + RViz, in one command | also MoveIt, `rafiqui_v2`, `rafiqui_v2_moveit_config` |

## 1. Raspberry Pi setup (once)

Use Ubuntu 24.04 (64-bit) with ROS 2 Jazzy, the same ROS version as the PC.

```bash
sudo apt install ros-jazzy-ros-base ros-jazzy-dynamixel-sdk ros-jazzy-control-msgs \
  ros-jazzy-robot-state-publisher ros-jazzy-tf2-ros python3-yaml python3-numpy \
  python3-pyqt5 python3-colcon-common-extensions python3-pip libhidapi-hidraw0
```

`python3-pyqt5` is for the status window (`robot.launch.py`, `robot_gui`). To also
run MoveIt on the Pi (the window's Start MoveIt button, `moveit.launch.py`), add
`ros-jazzy-moveit` and copy `rafiqui_v2` and `rafiqui_v2_moveit_config` too. Or let
rosdep install everything listed in the package.xml files:

```bash
sudo rosdep init; rosdep update      # once
cd ~/rafiqui_ws && rosdep install --from-paths src --ignore-src -r -y
```

Copy this folder into a workspace on the Pi (from the PC):

```bash
ssh <user>@<pi> mkdir -p ~/rafiqui_ws/src
scp -r ~/rafiqui_ws/src/rafiqui_driver <user>@<pi>:~/rafiqui_ws/src/
```

On the Pi:

```bash
cd ~/rafiqui_ws/src/rafiqui_driver
pip install --user --break-system-packages -r requirements.txt
sudo cp config/99-rafiqui-usb.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo usermod -aG dialout $USER     # then log out and back in
cd ~/rafiqui_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select rafiqui_driver
```

Unplug and replug both USB cables after installing the udev rules.

## 2. Run

### Everything on one computer (one command)

```bash
ros2 launch rafiqui_driver moveit.launch.py max_velocity:=0.5
ros2 launch rafiqui_driver moveit.launch.py max_velocity:=0.5 rviz:=false   # no screen
```

On the Pi this needs MoveIt (`sudo apt install ros-jazzy-moveit`) and the
`rafiqui_v2` and `rafiqui_v2_moveit_config` folders copied into `~/rafiqui_ws/src`
next to this package, then `colcon build`.

### Driver on the Pi, MoveIt + RViz on the PC

On the Pi:

```bash
source ~/rafiqui_ws/install/setup.bash
ros2 launch rafiqui_driver driver.launch.py max_velocity:=0.5
```

On the PC (MoveIt + RViz, without its own driver):

```bash
ros2 launch rafiqui_driver moveit.launch.py driver:=false max_velocity:=0.5
```

- Give `max_velocity` the **same value on both**: MoveIt plans at that speed and
  the driver caps the joints at it.
- Both computers must be on the same network with the same `ROS_DOMAIN_ID`
  (`export ROS_DOMAIN_ID=...` in `~/.bashrc` on both), and the same RMW.
- Check the link from the PC: `ros2 topic hz /joint_states` and `ros2 action list`.

Without a PC (driver only, e.g. Unity), let the Pi publish the robot model itself:

```bash
ros2 launch rafiqui_driver driver.launch.py description:=true unity:=true
```

Do not use `description:=true` together with the PC MoveIt launch: TF would be
published twice.

### Driver + status window, MoveIt from a button

```bash
ros2 launch rafiqui_driver robot.launch.py max_velocity:=2.0
```

Starts the driver, the robot model (URDF + TF) and the status window. MoveIt is
not started: press **Start MoveIt** in the window (tick or untick **RViz** and
**Go to 'home' after start** first). It runs
`moveit.launch.py driver:=false description:=false` with the driver's
max_velocity; its output goes to `~/.ros/log/rafiqui_moveit_<time>.log`.
**Stop MoveIt** stops it again; the driver keeps running and holding the arms.
Ctrl-C in the launch terminal stops everything, MoveIt included. Closing the
window stops a MoveIt started from it (after asking) but not the driver.

Other buttons (each asks first when the arms could drop):

- **Go home** (MoveIt box): the SRDF pose `home` through MoveIt (`go_home`).
- **Release all**: torque off on every motor (`/release_all`).
- **Home + reboot all**: Go home, then reboot every Dynamixel (`/reboot_motor all`)
  to clear all errors. Torque is off afterwards. Done in the home pose because a
  reboot resets the multi-turn count of the extended-position motors.
- **Motors tab**: per motor a Torque ON/OFF button (`/set_torque "<motor> on|off"`;
  ON holds the motor where it is) and a Reboot button for each Dynamixel.

### Status window

```bash
ros2 run rafiqui_driver robot_gui
```

Shows the driver's `/robot_status` (2 Hz): driver running or not, motor faults,
each controller (idle / moving with progress / last result), every joint
(position, command, place inside its URDF limits) and every Dynamixel (torque,
temperature, voltage, load or current, hardware error). The Log tab lists
warnings and errors from the driver, MoveIt and go_home. It only listens, so it
can run on the Pi or on any PC on the same ROS network, and it never uses the
serial bus. Needs PyQt5 (`sudo apt install python3-pyqt5`).

## Launch arguments

`moveit.launch.py` also takes `driver` (true), `rviz` (true), `start_tolerance`
(0.05 rad), `home_on_start` (true: move both arms to the SRDF pose `home` once
everything is up, through MoveIt) and `home_delay` (2 s), plus the driver
arguments below except `description`.

| Argument | Default | Meaning |
|---|---|---|
| `config_file` | `config/config.json` | Motor config, serial port |
| `joint_map` | `config/moveit_joints.yaml` | URDF joint -> motor map |
| `max_velocity` | 0.5 | rad/s, speed cap on every joint |
| `rate_hz` | 25 | Control loop rate |
| `description` | false | Also run robot_state_publisher + world->base_link |
| `unity` | false | Also start ros_tcp_endpoint (if installed) |

## Useful commands

```bash
ros2 topic pub --once /release_all std_msgs/msg/String "{data: all}"    # torque off
ros2 topic pub --once /reboot_motor std_msgs/msg/String "{data: r_z_shoulder}"
ros2 run rafiqui_driver joint_monitor                                   # live joints vs limits
```

Stopping the driver (Ctrl-C) switches the torque off: **the arms go limp**.

Only one driver can run per robot: a second one exits at
once with "Another Rafiqui driver is already running", before it opens any device
(lock file `/tmp/rafiqui-ttyUSB0.lock`, released automatically when the driver exits).

Files under `config/` are copied at build time: after editing them, rebuild, or
pass your own file with `config_file:=/path/config.json`.
