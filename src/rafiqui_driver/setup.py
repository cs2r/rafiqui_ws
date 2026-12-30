from glob import glob

from setuptools import find_packages, setup

package_name = 'rafiqui_driver'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md', 'requirements.txt']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rafiqui',
    maintainer_email='rafiqui@todo.todo',
    description='Rafiqui robot Python driver (Dynamixel + Hiwonder) with a MoveIt link, for the robot computer',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ros_driver = rafiqui_driver.ros_driver:main',
            'joint_monitor = rafiqui_driver.joint_monitor:main',
            'go_home = rafiqui_driver.go_home:main',
            'robot_gui = rafiqui_driver.robot_gui:main',
        ],
    },
)
