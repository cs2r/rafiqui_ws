# Rafiqui robot

ROS 2 workspace of the Rafiqui robot: a chest, two arms with 7 joints each, two hands and a neck.

**Work in progress:** the driver is being written again, step by step. Now it reads all the motors,
switches the torque on and off, moves the joints to their goals and shows the robot in a window.
**MoveIt does not move the robot yet.**
The last version that moves the arms with MoveIt is commit
[363edcd](https://github.com/cs2r/rafiqui_ws/tree/363edcd). It has its own README.

| Package | What it is |
|---|---|
| `rafiqui_ros_driver` | The driver of the motors, the window, the MoveIt node and the launch file. **Start here.** |
| `rafiqui_v2_moveit_config` | The MoveIt settings, the RViz file and the test script `pos_pub.py` |
| `rafiqui_v2` | The robot model (URDF and 3D files) |
| `rafiqui_driver` | The older driver. It is not needed for the new one |

## Safety

- The arms **drop** when the torque goes off, also when the driver stops. Hold them first.
- **The joints move at full speed.** Keep people away. For slow moves, set `SPEED = 15.0` in
  `driver_node.py` and build again.
- **The fingers and the neck are open from -120 to 120 degrees**, and a blocked joint keeps pushing
  until its torque goes off. Move them in small steps first.
- Keep the space around the arms free, and stay near the power switch of the motors.
- **Before you switch the motor power on:** turn the chest to the front and let both arms hang down,
  with the forearms turned 45 degrees. The chest and elbow motors forget their full turns without
  power. In another position they can read a wrong angle.

## Install

You need Ubuntu 24.04 and [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) (desktop).

1. Install the ROS packages:

   ```bash
   sudo apt update
   sudo apt install git build-essential python3-colcon-common-extensions python3-pip \
     python3-serial python3-yaml python3-pyqt5 libhidapi-hidraw0 \
     ros-jazzy-moveit ros-jazzy-moveit-py ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
     ros-jazzy-joint-state-topic-hardware-interface ros-jazzy-dynamixel-sdk \
     ros-jazzy-robot-state-publisher ros-jazzy-xacro
   ```

2. Install the Python library of the Hiwonder board (wrists, hands and neck):

   ```bash
   pip install --user --break-system-packages "xarm~=0.0.4" hidapi
   ```

3. Download and build:

   ```bash
   git clone https://github.com/cs2r/rafiqui_ws.git ~/rafiqui_ws
   cd ~/rafiqui_ws
   source /opt/ros/jazzy/setup.bash
   colcon build
   ```

4. Allow the use of the two USB devices. Then unplug both USB cables and plug them in again:

   ```bash
   sudo cp ~/rafiqui_ws/src/rafiqui_driver/config/99-rafiqui-usb.rules /etc/udev/rules.d/
   sudo udevadm control --reload-rules && sudo udevadm trigger
   ```

## Start the robot

1. Connect both USB devices **before** you start the driver. This must print two lines:

   ```bash
   lsusb | grep -E "0403:6014|0483:5750"
   ```

   | USB device | Motors |
   |---|---|
   | `0403:6014` FTDI | Chest and arms (Dynamixel) |
   | `0483:5750` STMicroelectronics | Wrists, hands and neck (Hiwonder) |

   In a virtual machine, connect both devices to the virtual machine first.

2. Start the driver. Wait for `Driver is running`:

   ```bash
   source ~/rafiqui_ws/install/setup.bash
   ros2 run rafiqui_ros_driver driver_node
   ```

   There must be no `Missing motors` line. The torque is off until you switch it on.

3. Open a second terminal and start the window:

   ```bash
   source ~/rafiqui_ws/install/setup.bash
   ros2 run rafiqui_ros_driver robot_interface
   ```

The window has three tabs: **Joints** (angle, range, torque and state), **Motors** (torque, temperature,
voltage, load and error) and **Log** (the messages of the driver). Its buttons:

| Button | What it does |
|---|---|
| Torque ON | A part of the robot, or one joint or motor in the tabs, holds where it is now |
| Torque OFF | Asks first. Then the part, joint or motor is free: an arm drops |
| Send | Moves the joint of the list to the angle of the slider. Its torque must be on |
| Reboot | Asks first. Restarts one Dynamixel to clear its error. Its torque goes off |
| Release all | Asks first. Torque off on every motor |
| Shutdown | Asks first. Releases all the motors and closes the driver and the window |

### With MoveIt and RViz

This starts the driver, the controllers, MoveIt and RViz. RViz shows the real robot and MoveIt can
plan, but **the robot does not move**, because the driver does not take the commands of MoveIt yet:

```bash
ros2 launch rafiqui_ros_driver robot.launch.py
```

Do not start `driver_node` at the same time: only one driver can use the motors. The option
`rviz:=false` starts it without RViz. The button "Shutdown" of the window also closes the launch.

## Topics

The driver listens to:

| Topic | Type | What it does |
|---|---|---|
| `/goal_command` | `sensor_msgs/JointState` | The goals of one or more joints in radians. Their torque must be on |
| `/torque_on`, `/torque_off` | `std_msgs/String` | `all`, a joint, a motor or a group, for example `left_arm` or `r_hand` |
| `/reboot` | `std_msgs/String` | Restarts Dynamixels to clear an error. Their torque goes off |
| `/stop_all` | `std_msgs/Empty` | Releases all the motors and stops the driver |

The driver publishes:

| Topic | Type | What it is |
|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | The joint angles in radians, 10 times per second |
| `/motor_status` | `diagnostic_msgs/DiagnosticArray` | The data and the errors of all 44 motors, once per second |

For example, this switches the torque of the chest on:

```bash
ros2 topic pub --once /torque_on std_msgs/msg/String "{data: chest}"
```

## How it works

```
motors <--USB--> driver_node -- /joint_states, /motor_status --> robot_interface (the window)
                      ^                                                |
                      +- /goal_command, /torque_on, /torque_off,       |
                         /reboot, /stop_all ---------------------------+
```

Only `driver_node` uses the USB devices. `robot.py` has the functions that talk to the motors.
The names, motors and limits of the joints are in `config/joints.yaml`.

A move: `goal_cb()` checks each goal and sends the good ones to the motors, once. The motors make the
whole move themselves. The driver does not watch if a joint arrives: look at its angle in the window.

Two numbers at the top of `driver_node.py` set the speed of a move:

- `SPEED`: degrees per second. 0, as it is now, means full speed.
- `ACCELERATION`: how fast the speed rises at the beginning and falls near the goal. A smaller number
  makes the moves softer. It works for the chest, shoulders and elbows. The wrists, the neck and the
  fingers cannot do it: their servos only take a goal and a time.

## Problems and solutions

| What you see | What to do |
|---|---|
| `no Hiwonder board` | The board of the wrists, hands and neck (`0483:5750`) is not connected. Connect it and start the driver again |
| `Missing motors` with all the chest and arm motors | Unplug the FTDI adapter (`0403:6014`), wait 5 seconds, plug it in again and start the driver again |
| `Another Rafiqui driver is already using ...` | A driver or a launch is still running. Stop it first |
| `DRIVER: NO DATA` or `DRIVER: WAITING` in the window | Start the driver |
| A `FAULT` with `no answer` for one second | A motor missed one message. This does no harm if it comes back |
| `overload` for `l_elbow_1` or `r_elbow_1` | The elbow was strongly bent for too long. Turn the forearm back to 45 degrees by hand, then press "Reboot" for this motor |
| A wrong angle of `Chest_Joint` | The chest motor counts a wrong turn. Stop the driver, turn the chest to the front by hand and switch the motor power off and on |

This shows all the motors and their angles. It only reads, so nothing moves. Stop the driver first:

```bash
cd ~/rafiqui_ws/src/rafiqui_ros_driver
python3 rafiqui_ros_driver/robot.py config/config.json
```

## Simulation

The Gazebo simulation is older than this driver. Its commands are in
`src/rafiqui_v2_moveit_config/readme.txt`.

## Licence

`rafiqui_ros_driver` and `rafiqui_driver`: Apache-2.0. `rafiqui_v2_moveit_config`: BSD-3-Clause.
`rafiqui_v2` has no licence yet.
