install ros-jazzy
sudo apt install ros-jazzy-moveit

sudo apt install ros-jazzy-joint-state-publisher ros-jazzy-joint-state-publisher-gui
sudo apt install ros-jazzy-controller-manager ros-jazzy-ros2-control ros-jazzy-ros2-controllers
sudo apt install ros-jazzy-moveit-py
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control



ros2 launch rafiqui_v2_moveit_config motion_planning_python_api_tutorial.launch.py example_file:="moveit_controller.py"

# in a second terminal, send test targets to both arms
ros2 run rafiqui_v2_moveit_config pos_pub.py

# robot alone in Gazebo (no controllers; add rviz:=true for RViz)
ros2 launch rafiqui_v2 gazebo.launch.py

# robot in Gazebo with ros2_control + MoveIt (move_group + RViz)
ros2 launch rafiqui_v2_moveit_config gazebo_moveit.launch.py
