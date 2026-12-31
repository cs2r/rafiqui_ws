from setuptools import find_packages, setup

package_name = 'rafiqui_ros_driver'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', [
            'config/config.json', 'config/joints.yaml', 'config/moveit_cpp.yaml',
            'config/rafiqui_v2_real.urdf.xacro', 'config/ros2_controllers.yaml']),
        ('share/' + package_name + '/launch', ['launch/robot.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rafiqui',
    maintainer_email='rafiqui@todo.todo',
    description='ROS 2 driver for the Rafiqui robot',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'driver_node = rafiqui_ros_driver.driver_node:main',
            'moveit_node = rafiqui_ros_driver.moveit_node:main',
            'robot_interface = rafiqui_ros_driver.robot_interface:main',
        ],
    },
)
