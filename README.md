# Rafiqui robot

ROS 2 workspace of the Rafiqui robot: a chest, two arms with 7 joints each, two hands and a neck.
The chest and the arms are controlled with MoveIt, on the real robot.

| Package | What it is |
|---|---|
| `rafiqui_ros_driver` | The driver of the motors, the MoveIt node and the launch file. **Start here.** |
| `rafiqui_v2_moveit_config` | The MoveIt settings, the RViz file and the test script `pos_pub.py` |
| `rafiqui_v2` | The robot model (URDF and 3D files) |
| `rafiqui_driver` | The older driver. It is not needed for the new one |

## Safety

- The arms **drop** when the torque goes off, also when you close the launch. Send them home first.
- Keep the space around the arms free, and stay near the power switch of the motors.
- Start slowly, for example with `max_speed:=15.0`.
- **Before you switch the motor power on:** turn the chest to the front and let both arms hang down,
  with the forearms turned as in the position "home" (45 degrees). The chest and elbow motors forget
  their full turns without power. In another position they can read a wrong angle.

## Install

You need Ubuntu 24.04 and [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) (desktop).

1. Install the ROS packages:

   ```bash
   sudo apt update
   sudo apt install git build-essential python3-colcon-common-extensions python3-pip \
     python3-serial python3-yaml libhidapi-hidraw0 \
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

1. Connect both USB devices **before** the launch. This must print two lines:

   ```bash
   lsusb | grep -E "0403:6014|0483:5750"
   ```

   | USB device | Motors |
   |---|---|
   | `0403:6014` FTDI | Chest and arms (Dynamixel) |
   | `0483:5750` STMicroelectronics | Wrists, hands and neck (Hiwonder) |

   In a virtual machine, connect both devices to the virtual machine first.

2. Start the driver, the controllers, MoveIt and RViz. Wait for `Ready for targets`:

   ```bash
   source ~/rafiqui_ws/install/setup.bash
   ros2 launch rafiqui_ros_driver robot.launch.py max_speed:=15.0
   ```

   There must be no "motor missing" line, and the robot in RViz must look like the real one.

3. Open a second terminal and switch the torque on. The motors stay off until you do this:

   ```bash
   source ~/rafiqui_ws/install/setup.bash
   for p in Chest_Joint right_arm left_arm; do
     ros2 topic pub --once /torque_on std_msgs/msg/String "{data: $p}"
   done
   ```

4. Bring the chest to the front:

   ```bash
   ros2 topic pub --once /chest/reset std_msgs/msg/Empty
   ```

### Options of the launch file

| Option | Default | Meaning |
|---|---|---|
| `max_speed` | `30.0` | The fastest a joint may move, in degrees per second |
| `rviz` | `true` | Open RViz |
| `driver` | `true` | Start the driver. Use `false` if it runs on another computer |

## Move the robot

**In RViz:** choose a planning group (`right_arm`, `left_arm`, `both_arms`, `chest` or `robot`),
move the marker to a goal and press "Plan & Execute".

**By topic:** send a pose for the palm, measured from `base_link`, in meters:

```bash
ros2 topic pub --once /right_arm/target_pose geometry_msgs/msg/PoseStamped "{header: {frame_id: base_link}, pose: {position: {x: 0.56, y: -0.229, z: 0.14}, orientation: {x: 0.30, y: 0.35, z: 0.63, w: 0.58}}}"
```

**With the test script:** it sends a target to each arm, and each arm home. The chest must be at 0.
The left arm bends its elbow to about 100 degrees. Press Ctrl-C after the fourth `Arrived`:

```bash
ros2 run rafiqui_v2_moveit_config pos_pub.py
```

**Before you close the launch,** send both arms home and wait for `Arrived` two times:

```bash
ros2 topic pub --once /right_arm/reset std_msgs/msg/Empty
ros2 topic pub --once /left_arm/reset std_msgs/msg/Empty
```

## Topics

The MoveIt node listens to:

| Topic | Type | What it does |
|---|---|---|
| `/right_arm/target_pose`, `/left_arm/target_pose` | `geometry_msgs/PoseStamped` | Moves the palm to a pose |
| `/right_arm/reset`, `/left_arm/reset`, `/chest/reset` | `std_msgs/Empty` | Moves to "home" |

The driver listens to:

| Topic | Type | What it does |
|---|---|---|
| `/torque_on`, `/torque_off` | `std_msgs/String` | `all`, a joint, a motor or a group, for example `left_arm` or `r_hand` |
| `/reboot` | `std_msgs/String` | Restarts a Dynamixel motor after an error |
| `/joint_commands` | `sensor_msgs/JointState` | Joint angles in radians. The controllers send them |

The driver publishes:

| Topic | Type | What it is |
|---|---|---|
| `/joint_states` | `sensor_msgs/JointState` | The joint angles in radians |
| `/motor_status` | `diagnostic_msgs/DiagnosticArray` | Load, temperature, voltage and errors of the motors |

## How it works

```
target pose or reset --> moveit_node --+
                                       +--> controllers --> /joint_commands --> driver_node --> motors
RViz "Plan & Execute" --> move_group --+    (ros2_control)
```

`moveit_node` and `move_group` plan a path without collisions. The controllers follow it, and
`driver_node` sends every step to the motors. Only `driver_node` uses the USB devices.

## Problems and solutions

| What you see | What to do |
|---|---|
| `motor missing` for the wrists | The Hiwonder board (`0483:5750`) is not connected. Connect it and start the launch again |
| All chest and arm motors: `There is no status packet` | Unplug the FTDI adapter (`0403:6014`), wait 5 seconds, plug it in again and start the launch again |
| `its torque is off` | Switch the torque on, see above |
| `overload` for `l_elbow_1` or `r_elbow_1` | The elbow was strongly bent for too long. Close the launch, turn the forearm back to "home" by hand and switch the motor power off and on |
| `Chest_Joint ... outside bounds` | The chest motor counts a wrong turn. Close the launch, turn the chest to the front by hand and switch the motor power off and on |
| `Planning failed` | The arm cannot reach the target, or the chest is turned. Send `/chest/reset` first |

This shows all the motors and their angles. It only reads, so nothing moves. Close the launch first:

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
