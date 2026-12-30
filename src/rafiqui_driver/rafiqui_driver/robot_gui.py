#!/usr/bin/env python3
"""Rafiqui robot status window.

Shows what the driver (ros_driver) reports, without touching the serial bus:

  /robot_status   std_msgs/String (JSON)   controllers, joints, motors, faults
  /joint_states   sensor_msgs/JointState   only used to show the update rate
  /rosout         rcl_interfaces/Log       warnings and errors of the robot nodes

Run it next to the driver (on the robot or on any PC on the same ROS network):
  ros2 run rafiqui_driver robot_gui
or start the driver and this window together:
  ros2 launch rafiqui_driver robot.launch.py

Buttons (they send commands to the driver, which does the work):
  Rafiqui bar   Release all (/release_all), Home + reboot all (go_home, then
                /reboot_motor "all")
  MoveIt box    Go home (runs go_home: the SRDF pose 'home' through MoveIt)
  Motors tab    Torque ON/OFF per motor (/set_torque "<motor> on|off"),
                Reboot per Dynamixel (/reboot_motor "<motor>")

The MoveIt box starts and stops MoveIt (+ RViz) for the running driver:
  ros2 launch rafiqui_driver moveit.launch.py driver:=false description:=false max_velocity:=<driver's>
"""
import collections
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.action import get_action_names_and_types
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.msg import Log
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QColor, QFont
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QFrame, QGridLayout, QGroupBox, QHBoxLayout, QHeaderView, QLabel,
    QMainWindow, QMessageBox, QPlainTextEdit, QProgressBar, QPushButton, QTableWidget,
    QTableWidgetItem, QTabWidget, QVBoxLayout, QWidget)

STALE_S = 2.0           # no /robot_status for this long -> driver shown as lost
TEMP_WARN, TEMP_HOT = 60, 70        # deg C (the motors shut down at 80 by default)
VOLT_MIN, VOLT_MAX = 11.0, 14.0     # V, for the 12 V supply
LOAD_WARN = 70.0                    # % of the motor's maximum

GREEN, ORANGE, RED, GREY, BLUE = '#2e7d32', '#ef6c00', '#c62828', '#757575', '#1565c0'
BG = {'ok': QColor('#e8f5e9'), 'warn': QColor('#fff3e0'), 'bad': QColor('#ffebee'),
      'off': QColor('#f5f5f5')}
KIND = {'dx': 'Dynamixel', 'elbow': 'Elbow pair', 'hw': 'Hiwonder', 'sim': 'Simulated'}
LOG_NODES = ('robot_node', 'move_group', 'go_home')
LEVEL = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}
SHUTDOWN_EXIT_CODE = 3   # robot.launch.py ends the whole launch when the window exits with this
STOP_TERM_S, STOP_KILL_S = 8.0, 12.0   # escalate a MoveIt stop (robot.launch kills the window at 15 s)
GRAPH_STALE_S = 30.0    # a killed move_group can stay in the ROS node list this long


class HomeProcess:
    """go_home run once in its own process (the SRDF pose 'home' through MoveIt)."""

    def __init__(self):
        self.proc = None
        self.then = None        # what to do after a successful move ('reboot')
        self.log_path = None

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def start(self, then=None):
        cmd = ['ros2', 'run', 'rafiqui_driver', 'go_home', '--ros-args', '-p', 'delay:=0.0']
        log_dir = os.path.join(os.path.expanduser('~'), '.ros', 'log')
        os.makedirs(log_dir, exist_ok=True)
        self.log_path = os.path.join(log_dir, time.strftime('rafiqui_go_home_%Y%m%d_%H%M%S.log'))
        with open(self.log_path, 'w') as out:
            self.proc = subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT,
                                         stdin=subprocess.DEVNULL, start_new_session=True)
        self.then = then

    def finished(self):
        """Exit code once, the first time it is seen finished; None otherwise."""
        if self.proc is None or self.proc.poll() is None:
            return None
        code = self.proc.returncode
        self.proc = None
        return code

    def stop(self):
        if self.running():
            try:
                os.killpg(self.proc.pid, signal.SIGINT)
            except ProcessLookupError:
                pass

    def tail(self, n=6):
        try:
            with open(self.log_path) as f:
                return f.readlines()[-n:]
        except (OSError, TypeError):
            return []


class MoveItProcess:
    """MoveIt + RViz launched by the window, in its own process group so that
    stopping it never touches the driver."""

    def __init__(self):
        self.proc = None
        self.stop_time = None
        self.log_path = None
        self.exit_code = None
        self.exit_time = None

    def recently_exited(self):
        return self.exit_time is not None and time.time() - self.exit_time < GRAPH_STALE_S

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def start(self, max_velocity, rviz, home):
        cmd = ['ros2', 'launch', 'rafiqui_driver', 'moveit.launch.py',
               'driver:=false', 'description:=false', f'max_velocity:={max_velocity}',
               f'rviz:={str(rviz).lower()}', f'home_on_start:={str(home).lower()}']
        log_dir = os.path.join(os.path.expanduser('~'), '.ros', 'log')
        os.makedirs(log_dir, exist_ok=True)
        self.log_path = os.path.join(log_dir, time.strftime('rafiqui_moveit_%Y%m%d_%H%M%S.log'))
        with open(self.log_path, 'w') as out:
            out.write(' '.join(cmd) + '\n')
            out.flush()
            self.proc = subprocess.Popen(cmd, stdout=out, stderr=subprocess.STDOUT,
                                         stdin=subprocess.DEVNULL, start_new_session=True)
        self.stop_time = None
        self.exit_code = None
        self.exit_time = None
        return cmd

    def _signal(self, sig):
        try:
            os.killpg(self.proc.pid, sig)
        except ProcessLookupError:
            pass

    def stop(self):
        """Ctrl-C to the whole launch (as in a terminal); poll() escalates if needed."""
        if self.running() and self.stop_time is None:
            self.stop_time = time.time()
            self._signal(signal.SIGINT)

    def poll(self):
        """Call regularly: escalates a stop that takes too long, records the exit."""
        if self.proc is None:
            return
        code = self.proc.poll()
        if code is not None:
            if self.exit_code is None:
                self.exit_code = code
                self.exit_time = time.time()
                # a stopped launch can leave nodes behind in its group
                self._signal(signal.SIGKILL)
            return
        if self.stop_time is not None:
            waited = time.time() - self.stop_time
            if waited > STOP_KILL_S:
                self._signal(signal.SIGKILL)
            elif waited > STOP_TERM_S:
                self._signal(signal.SIGTERM)

    def stop_and_wait(self, timeout=STOP_KILL_S + 5):
        if not self.running():
            return
        self.stop()
        end = time.time() + timeout
        while self.running() and time.time() < end:
            self.poll()
            time.sleep(0.1)
        self.poll()
        if self.running():
            self._signal(signal.SIGKILL)

    def tail(self, n=15):
        try:
            with open(self.log_path) as f:
                return f.readlines()[-n:]
        except (OSError, TypeError):
            return []


class StatusListener(Node):
    """Keeps the latest robot status. Runs in its own thread; the window reads it."""

    def __init__(self):
        super().__init__('robot_gui')
        self.status = None
        self.status_time = 0.0
        self.js_times = collections.deque(maxlen=50)
        self.log = collections.deque(maxlen=500)   # (seq, stamp, level, node, text)
        self.log_seq = 0
        self.create_subscription(String, '/robot_status', self._status, 10)
        self.create_subscription(JointState, '/joint_states', self._joint_states, 10)
        rosout_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Log, '/rosout', self._rosout, rosout_qos)
        # commands to the driver
        self.reboot_pub = self.create_publisher(String, '/reboot_motor', 10)
        self.release_pub = self.create_publisher(String, '/release_all', 10)
        self.torque_pub = self.create_publisher(String, '/set_torque', 10)

    def send(self, pub, text):
        pub.publish(String(data=text))

    def _status(self, msg):
        try:
            self.status = json.loads(msg.data)
            self.status_time = time.time()
        except ValueError:
            self.get_logger().warning('bad /robot_status message', throttle_duration_sec=5.0)

    def _joint_states(self, msg):
        self.js_times.append(time.time())

    def _rosout(self, msg):
        if msg.name not in LOG_NODES:
            return
        # all warnings/errors, plus the driver's own info lines (moves, reboots)
        if msg.level >= Log.WARN or (msg.name == 'robot_node' and msg.level >= Log.INFO):
            t = msg.stamp.sec + msg.stamp.nanosec * 1e-9
            self.log_seq += 1
            self.log.append((self.log_seq, t, msg.level, msg.name, msg.msg))

    def node_running(self, name):
        try:
            return name in self.get_node_names()
        except Exception:
            return False

    def moveit_ready(self):
        """move_group has finished loading: its MoveGroup action server is up."""
        try:
            return any(n == '/move_action' for n, _ in get_action_names_and_types(self))
        except Exception:
            return False

    def joint_states_hz(self):
        t = list(self.js_times)
        if len(t) < 2 or time.time() - t[-1] > STALE_S:
            return 0.0
        return (len(t) - 1) / (t[-1] - t[0])


def deg(rad):
    return None if rad is None else math.degrees(rad)


def fmt(v, digits=1, unit=''):
    return '—' if v is None else f'{v:.{digits}f}{unit}'


def item(text, level=None, align=Qt.AlignCenter, tip=None):
    it = QTableWidgetItem(text)
    it.setTextAlignment(align | Qt.AlignVCenter)
    it.setFlags(Qt.ItemIsEnabled | Qt.ItemIsSelectable)
    if level:
        it.setBackground(BG[level])
    if tip:
        it.setToolTip(tip)
    return it


def badge(label, text, color):
    if label.text() == text and label.property('badge_color') == color:
        return   # restyling a widget is expensive: only when it changes
    label.setText(text)
    label.setProperty('badge_color', color)
    label.setStyleSheet(f'color: white; background: {color}; border-radius: 4px; '
                        'padding: 3px 8px; font-weight: bold;')


def set_style(widget, style):
    if widget.styleSheet() != style:
        widget.setStyleSheet(style)


class RobotGui(QMainWindow):
    def __init__(self, listener):
        super().__init__()
        self.listener = listener
        self.moveit = MoveItProcess()
        self.home = HomeProcess()
        self.motor_buttons = {}   # motor name -> (torque button, reboot button or None)
        self.log_shown = 0   # seq of the last log line shown
        self.setWindowTitle('Rafiqui robot status')
        self.resize(1150, 760)

        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.addWidget(self._build_header())
        root.addWidget(self._build_moveit())
        root.addWidget(self._build_controllers())

        self.tabs = QTabWidget()
        self.joints_table = self._table(
            ['Joint', 'Position (°)', 'Command (°)', 'Range', 'Min (°)', 'Max (°)', 'Type',
             'Motors', 'Status'])
        self.motors_table = self._table(
            ['Motor', 'ID', 'Model', 'Joints', 'Torque', 'Temp (°C)', 'Voltage (V)',
             'Load (%)', 'Error', 'Reboot'])
        mh = self.motors_table.horizontalHeader()
        mh.setStretchLastSection(False)
        mh.setSectionResizeMode(8, QHeaderView.Stretch)      # Error takes the spare width
        mh.setSectionResizeMode(4, QHeaderView.Fixed)
        mh.setSectionResizeMode(9, QHeaderView.Fixed)
        self.motors_table.setColumnWidth(4, 80)
        self.motors_table.setColumnWidth(9, 100)
        self.log_view = QPlainTextEdit(readOnly=True)
        self.log_view.setFont(QFont('Monospace', 9))
        self.log_view.setMaximumBlockCount(1000)
        self.log_view.setPlaceholderText(
            'Driver, MoveIt and go_home warnings and errors, and the driver\'s moves, '
            'appear here as they happen.')
        self.tabs.addTab(self.joints_table, 'Joints')
        self.tabs.addTab(self.motors_table, 'Motors')
        self.tabs.addTab(self.log_view, 'Log')
        root.addWidget(self.tabs, 1)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(200)
        self.refresh()

    # ------------------------------------------------------------------ layout
    def _build_header(self):
        box = QFrame()
        box.setFrameShape(QFrame.StyledPanel)
        lay = QHBoxLayout(box)
        title = QLabel('Rafiqui')
        title.setFont(QFont('Sans', 16, QFont.Bold))
        lay.addWidget(title)
        lay.addSpacing(16)
        self.driver_badge = QLabel()
        self.fault_badge = QLabel()
        lay.addWidget(self.driver_badge)
        lay.addWidget(self.fault_badge)
        lay.addSpacing(16)
        self.info = QLabel()
        lay.addWidget(self.info, 1)
        self.home_reboot_btn = QPushButton('Home + reboot all')
        self.home_reboot_btn.setToolTip("Move to 'home' through MoveIt, then reboot every Dynamixel "
                                        '(clears all errors; torque is OFF afterwards)')
        self.home_reboot_btn.clicked.connect(self.home_and_reboot)
        self.release_btn = QPushButton('Release all')
        self.release_btn.setToolTip('Torque OFF on every motor: the arms go limp')
        self.release_btn.setStyleSheet(f'QPushButton {{ color: white; background: {RED}; '
                                       'font-weight: bold; padding: 4px 10px; }'
                                       'QPushButton:disabled { background: #bdbdbd; }')
        self.release_btn.clicked.connect(self.release_all)
        self.shutdown_btn = QPushButton('Shutdown')
        under_launch = os.environ.get('RAFIQUI_ROBOT_LAUNCH') == '1'
        self.shutdown_btn.setToolTip(
            'Stop MoveIt and the driver (torque OFF on every motor) and close everything'
            if under_launch else
            'Stop MoveIt, release all motors and close this window (the driver was not '
            'started by robot.launch.py, so it keeps running)')
        self.shutdown_btn.setStyleSheet('QPushButton { color: white; background: #212121; '
                                        'font-weight: bold; padding: 4px 10px; }')
        self.shutdown_btn.clicked.connect(self.shutdown)
        lay.addWidget(self.home_reboot_btn)
        lay.addWidget(self.release_btn)
        lay.addWidget(self.shutdown_btn)
        return box

    def _moveit_ready(self):
        return (self.listener.node_running('move_group') and self.listener.moveit_ready()
                and self.moveit.stop_time is None and not self.moveit.recently_exited())

    def shutdown(self):
        """Go home first (through MoveIt), then stop everything."""
        under_launch = os.environ.get('RAFIQUI_ROBOT_LAUNCH') == '1'
        what = ('MoveIt, the driver and this window' if under_launch
                else 'MoveIt and this window, and release all motors')
        limp = 'Torque then goes OFF on every motor: the arms and the chest go limp.'
        if self._moveit_ready():
            if not self.confirm('Shutdown', f"Move the robot to 'home', then stop {what}?\n\n{limp}"):
                return
            self.shutdown_btn.setEnabled(False)
            self.shutdown_btn.setText('Going home...')
            if self.home.running():
                self.home.then = 'shutdown'      # a Go home is already on its way
            else:
                self.home.start(then='shutdown')
            self._log_local(30, "Shutdown: going to 'home' first")
            return
        if not self.confirm('Shutdown', "MoveIt is not running, so the robot cannot go to "
                            f"'home' first.\n\nStop {what} anyway?\n\n{limp} "
                            'They may drop.'):
            return
        self._shutdown_now()

    def _shutdown_now(self):
        under_launch = os.environ.get('RAFIQUI_ROBOT_LAUNCH') == '1'
        self.shutdown_btn.setEnabled(False)
        self.shutdown_btn.setText('Shutting down...')
        self._log_local(30, 'Shutdown: stopping everything')
        QApplication.processEvents()
        self.home.stop()
        self.moveit.stop_and_wait()
        if not under_launch:
            # no launch to end: at least leave the robot without torque
            self.listener.send(self.listener.release_pub, 'gui shutdown')
            time.sleep(0.5)
        self.shutting_down = True
        QApplication.instance().exit(SHUTDOWN_EXIT_CODE)

    def confirm(self, title, text):
        return QMessageBox.question(self, title, text) == QMessageBox.Yes

    def release_all(self):
        if self.confirm('Release all', 'Switch torque OFF on every motor?\n\n'
                        'The arms and the chest go limp and may drop.'):
            if self.home.running():
                self.home.then = None
                self.home.stop()
            self.shutdown_btn.setEnabled(True)     # a shutdown waiting for 'home' is cancelled
            self.shutdown_btn.setText('Shutdown')
            self.listener.send(self.listener.release_pub, 'gui')
            self._log_local(30, 'Release all: torque OFF on every motor')

    def go_home(self):
        self.home.start()
        self._log_local(20, "Going to 'home'")
        self.refresh()

    def home_and_reboot(self):
        if self.confirm('Home + reboot all',
                        "Move to 'home', then reboot every Dynamixel?\n\n"
                        'The reboot clears all motor errors, but leaves torque OFF: '
                        'the arms go limp in the home pose.'):
            self.home.start(then='reboot')
            self._log_local(20, "Going to 'home', then rebooting all Dynamixels")
            self.refresh()

    def _refresh_home(self):
        code = self.home.finished()
        if code is None:
            return
        if self.home.then == 'shutdown':
            self.home.then = None
            if code == 0:
                self._log_local(20, "At 'home': shutting down")
                self._shutdown_now()
                return
            self._log_local(40, f"Go home failed (code {code}). Output: {self.home.log_path}")
            for line in self.home.tail():
                self._log_local(40, line.rstrip())
            if self.confirm('Shutdown', "The robot could not go to 'home'.\n\n"
                            'Shut down anyway? The arms and the chest go limp and may drop.'):
                self._shutdown_now()
            else:
                self.shutdown_btn.setEnabled(True)
                self.shutdown_btn.setText('Shutdown')
            return
        if code == 0:
            self._log_local(20, "At 'home'")
            if self.home.then == 'reboot':
                self.listener.send(self.listener.reboot_pub, 'all')
                self._log_local(30, 'Rebooting all Dynamixels: torque is OFF until the next move')
        else:
            what = 'not rebooting' if self.home.then == 'reboot' else ''
            self._log_local(40, f"Go home failed (code {code}){'; ' + what if what else ''}. "
                                f'Output: {self.home.log_path}')
            for line in self.home.tail():
                self._log_local(40, line.rstrip())
        self.home.then = None

    def _build_moveit(self):
        box = QGroupBox('MoveIt')
        lay = QHBoxLayout(box)
        self.moveit_badge = QLabel()
        self.moveit_badge.setMinimumWidth(150)
        self.start_btn = QPushButton('Start MoveIt')
        self.stop_btn = QPushButton('Stop MoveIt')
        self.start_btn.clicked.connect(self.start_moveit)
        self.stop_btn.clicked.connect(self.stop_moveit)
        self.rviz_box = QCheckBox('RViz')
        self.rviz_box.setChecked(True)
        self.home_box = QCheckBox("Go to 'home' after start")
        self.home_box.setChecked(True)
        self.home_box.setToolTip("Moves both arms and the chest to the SRDF pose 'home' "
                                 'as soon as MoveIt is ready')
        self.moveit_info = QLabel()
        self.moveit_info.setStyleSheet(f'color: {GREY};')
        self.go_home_btn = QPushButton('Go home')
        self.go_home_btn.setToolTip("Move both arms and the chest to the SRDF pose 'home'")
        self.go_home_btn.clicked.connect(self.go_home)
        for w in (self.moveit_badge, self.start_btn, self.stop_btn, self.rviz_box, self.home_box):
            lay.addWidget(w)
        lay.addSpacing(16)
        lay.addWidget(self.go_home_btn)
        lay.addWidget(self.moveit_info, 1)
        return box

    def start_moveit(self):
        s = self.listener.status
        if s is None:
            return
        vel = s.get('max_velocity', 0.5)
        cmd = self.moveit.start(vel, self.rviz_box.isChecked(), self.home_box.isChecked())
        self._log_local(20, 'Starting MoveIt: ' + ' '.join(cmd))
        self._log_local(20, f'MoveIt output: {self.moveit.log_path}')
        self.refresh()

    def stop_moveit(self):
        if self.moveit.running():
            self._log_local(20, 'Stopping MoveIt')
            self.moveit.stop()
        self.refresh()

    def _log_local(self, level, text):
        self.listener.log_seq += 1
        self.listener.log.append((self.listener.log_seq, time.time(), level, 'robot_gui', text))

    def _refresh_moveit(self, live):
        mp = self.moveit
        had_exit = mp.exit_code
        mp.poll()
        # right after our MoveIt exits, the node list may still show it: ignore that
        group_up = self.listener.node_running('move_group') and not mp.recently_exited()
        if mp.running():
            if mp.stop_time is not None:
                badge(self.moveit_badge, 'STOPPING', ORANGE)
            elif group_up and self.listener.moveit_ready():
                badge(self.moveit_badge, 'RUNNING', GREEN)
            else:
                badge(self.moveit_badge, 'STARTING', BLUE)
            self.start_btn.setEnabled(False)
            self.stop_btn.setEnabled(mp.stop_time is None)
            self.moveit_info.setText(f'output: {mp.log_path}')
        elif group_up:
            # started from a terminal: don't start a second move_group
            badge(self.moveit_badge, 'RUNNING (elsewhere)', GREEN)
            self.start_btn.setEnabled(False)
            self.stop_btn.setEnabled(False)
            self.moveit_info.setText('move_group was started outside this window')
        else:
            if mp.proc is not None and mp.exit_code not in (None, 0) and mp.stop_time is None:
                badge(self.moveit_badge, f'EXITED ({mp.exit_code})', RED)
            else:
                badge(self.moveit_badge, 'STOPPED', GREY)
            self.start_btn.setEnabled(live)
            self.stop_btn.setEnabled(False)
            self.moveit_info.setText('' if live else 'needs the driver running')
        for w in (self.rviz_box, self.home_box):
            w.setEnabled(self.start_btn.isEnabled())
        ready = live and group_up and self.listener.moveit_ready() and mp.stop_time is None
        busy = self.home.running() or not self.shutdown_btn.isEnabled()
        self.go_home_btn.setEnabled(ready and not busy)
        self.go_home_btn.setText('Going home...' if busy else 'Go home')
        self.home_reboot_btn.setEnabled(ready and not busy)
        self.home_reboot_btn.setToolTip(
            ("Move to 'home' through MoveIt, then reboot every Dynamixel "
             '(clears all errors; torque is OFF afterwards)') if ready else 'Needs MoveIt running')
        self.release_btn.setEnabled(live)
        if had_exit is None and mp.exit_code is not None:
            if mp.stop_time is not None:
                self._log_local(20, 'MoveIt stopped')
            else:
                self._log_local(40, f'MoveIt exited by itself (code {mp.exit_code}). Last output:')
                for line in mp.tail():
                    self._log_local(40, line.rstrip())

    def closeEvent(self, event):
        if getattr(self, 'shutting_down', False):
            event.accept()
            return
        if self.moveit.running():
            answer = QMessageBox.question(
                self, 'Close', 'MoveIt was started from this window and is still running.\n'
                'Stop MoveIt and close?\n\n(The driver keeps running either way.)')
            if answer != QMessageBox.Yes:
                event.ignore()
                return
            self.moveit_badge.setText('STOPPING')
            QApplication.processEvents()
            self.moveit.stop_and_wait()
        event.accept()

    def _build_controllers(self):
        box = QGroupBox('Controllers')
        grid = QGridLayout(box)
        self.ctrl_widgets = {}
        self.ctrl_grid = grid
        return box

    def _controller_row(self, name):
        row = len(self.ctrl_widgets)
        name_label = QLabel(name)
        name_label.setMinimumWidth(170)
        state = QLabel()
        state.setMinimumWidth(80)
        bar = QProgressBar()
        bar.setRange(0, 100)
        bar.setMaximumHeight(16)
        last = QLabel()
        for col, w in enumerate((name_label, state, bar, last)):
            self.ctrl_grid.addWidget(w, row, col)
        self.ctrl_grid.setColumnStretch(2, 1)
        self.ctrl_grid.setColumnStretch(3, 2)
        self.ctrl_widgets[name] = (state, bar, last)
        return self.ctrl_widgets[name]

    @staticmethod
    def _fit_columns(t, skip=()):
        for c in range(t.columnCount()):
            if c not in skip and t.horizontalHeader().sectionResizeMode(c) == QHeaderView.Interactive:
                t.resizeColumnToContents(c)

    @staticmethod
    def _table(headers):
        t = QTableWidget(0, len(headers))
        t.setHorizontalHeaderLabels(headers)
        t.verticalHeader().setVisible(False)
        t.setAlternatingRowColors(False)
        t.setEditTriggers(QTableWidget.NoEditTriggers)
        h = t.horizontalHeader()
        h.setSectionResizeMode(QHeaderView.Interactive)   # sized once in _fit_columns
        h.setStretchLastSection(True)
        return t

    # ------------------------------------------------------------------ refresh
    def refresh(self):
        s = self.listener.status
        age = time.time() - self.listener.status_time
        live = s is not None and age < STALE_S
        js_hz = self.listener.joint_states_hz()

        self._refresh_moveit(live)
        self._refresh_home()

        if s is None:
            badge(self.driver_badge, 'DRIVER: WAITING', GREY)
        elif not live:
            badge(self.driver_badge, f'DRIVER: NO DATA ({age:.0f} s)', RED)
        else:
            badge(self.driver_badge, 'DRIVER: RUNNING', GREEN)

        if s is None:
            badge(self.fault_badge, 'FAULTS: ?', GREY)
            self.info.setText('Waiting for /robot_status from the driver '
                              '(ros2 launch rafiqui_driver driver.launch.py)')
        else:
            faults = s.get('faults', {})
            if faults:
                badge(self.fault_badge, 'FAULT: ' + ', '.join(faults), RED)
            else:
                badge(self.fault_badge, 'NO FAULTS', GREEN)
            up = int(s.get('uptime', 0))
            loop_mean, loop_max = s.get('loop_ms', [0, 0])
            self.info.setText(
                f"up {up // 3600}:{up // 60 % 60:02d}:{up % 60:02d}   |   "
                f"loop {s.get('rate_hz', 0):.0f} Hz, {loop_mean:.1f} ms (max {loop_max:.1f})   |   "
                f"/joint_states {js_hz:.0f} Hz   |   max velocity {s.get('max_velocity', 0)} rad/s")

            # the driver sends 2 status messages a second: redraw the tables only
            # when a new one arrived (or the driver was just lost / found again)
            key = (self.listener.status_time, live)
            if key != getattr(self, '_shown_status', None):
                self._shown_status = key
                self._refresh_controllers(s, live)
                self._refresh_joints(s, live)
                self._refresh_motors(s, live)
        self._refresh_log()

    def _refresh_controllers(self, s, live):
        for name, c in s.get('controllers', {}).items():
            state, bar, last = self.ctrl_widgets.get(name) or self._controller_row(name)
            if not live:
                badge(state, '?', GREY)
                bar.setValue(0)
            elif c['state'] == 'moving':
                badge(state, 'MOVING', BLUE)
                bar.setValue(int(100 * (c.get('progress') or 0)))
            else:
                badge(state, 'IDLE', GREY)
                bar.setValue(0)
            bar.setTextVisible(live and c['state'] == 'moving')
            text = c.get('last') or ''
            color = RED if text.startswith('aborted') else (ORANGE if text == 'canceled' else 'black')
            last.setText(f'last: {text}' if text else '')
            set_style(last, f'color: {color};')

    def _refresh_joints(self, s, live):
        joints = s.get('joints', {})
        faults = s.get('faults', {})
        t = self.joints_table
        new_rows = t.rowCount() != len(joints)
        if new_rows:
            t.setRowCount(len(joints))
        for row, (name, j) in enumerate(joints.items()):
            pos, cmd = deg(j.get('position')), deg(j.get('command'))
            lo, hi = deg(j.get('lower')), deg(j.get('upper'))
            bad_motors = [m for m in j.get('motors', []) if m in faults]

            if bad_motors:
                status, level = 'FAULT: ' + ', '.join(bad_motors), 'bad'
            elif j.get('kind') == 'sim':
                status, level = 'simulated', 'off'
            elif j.get('read_failures', 0) >= 3:
                status, level = f"no reading ({j['read_failures']}×)", 'bad'
            elif pos is not None and lo is not None and (pos < lo - 1 or pos > hi + 1):
                status, level = 'outside limits', 'warn'
            elif not live:
                status, level = 'no data', 'off'
            else:
                status, level = 'ok', 'ok'

            self._cell(t, row, 0, name, align=Qt.AlignLeft)
            self._cell(t, row, 1, fmt(pos))
            self._cell(t, row, 2, fmt(cmd))
            bar = t.cellWidget(row, 3)
            if bar is None:
                bar = QProgressBar()
                bar.setRange(0, 1000)
                bar.setTextVisible(False)
                bar.setMaximumHeight(14)
                t.setCellWidget(row, 3, bar)
            if pos is not None and lo is not None and hi is not None and hi > lo:
                bar.setValue(int(1000 * min(1.0, max(0.0, (pos - lo) / (hi - lo)))))
            else:
                bar.setValue(0)
            self._cell(t, row, 4, fmt(lo))
            self._cell(t, row, 5, fmt(hi))
            self._cell(t, row, 6, KIND.get(j.get('kind'), j.get('kind', '')))
            self._cell(t, row, 7, ', '.join(j.get('motors', [])), align=Qt.AlignLeft)
            self._cell(t, row, 8, status, level)
        if new_rows:
            t.horizontalHeader().setSectionResizeMode(3, QHeaderView.Fixed)
            t.setColumnWidth(3, 160)
            self._fit_columns(t)

    @staticmethod
    def _cell(t, row, col, text, level=None, align=Qt.AlignCenter, tip=None):
        """Set a table cell, touching Qt only when something changed (creating
        items for every cell on every refresh made the window use a whole CPU
        core on a Raspberry Pi)."""
        it = t.item(row, col)
        if it is None:
            t.setItem(row, col, item(text, level, align, tip))
            return
        if it.text() != text:
            it.setText(text)
        bg = BG[level] if level else QColor(0, 0, 0, 0)
        if it.background().color() != bg:
            it.setBackground(bg)
        if (tip or '') != it.toolTip():
            it.setToolTip(tip or '')

    def _motor_widgets(self, name, m):
        if name not in self.motor_buttons:
            torque = QPushButton()
            torque.setFlat(False)
            torque.clicked.connect(lambda _=False, n=name: self.toggle_torque(n))
            reboot = None
            if not m.get('hw'):
                reboot = QPushButton('Reboot')
                reboot.setToolTip('Clear this motor\'s hardware error (torque is OFF afterwards)')
                reboot.clicked.connect(lambda _=False, n=name: self.reboot_motor(n))
            self.motor_buttons[name] = (torque, reboot)
        return self.motor_buttons[name]

    def toggle_torque(self, name):
        m = (self.listener.status or {}).get('motors', {}).get(name, {})
        turn_on = not m.get('torque')
        if not turn_on and not self.confirm(
                'Torque OFF', f"Switch torque OFF on {name}?\n\n"
                f"{', '.join(m.get('joints', [])) or 'Its joint'} will go limp and may drop."):
            return
        self.listener.send(self.listener.torque_pub, f"{name} {'on' if turn_on else 'off'}")
        self._log_local(20, f"{name}: torque {'ON' if turn_on else 'OFF'} requested")

    def reboot_motor(self, name):
        m = (self.listener.status or {}).get('motors', {}).get(name, {})
        if self.confirm('Reboot motor', f"Reboot {name} (ID {m.get('id', '?')})?\n\n"
                        'It clears its hardware error, but its torque goes OFF: '
                        f"{', '.join(m.get('joints', [])) or 'its joint'} may drop."):
            self.listener.send(self.listener.reboot_pub, name)
            self._log_local(30, f'Rebooting {name}')

    def _refresh_motors(self, s, live):
        motors = s.get('motors', {})
        t = self.motors_table
        if t.rowCount() != len(motors) or list(motors) != getattr(self, '_motor_rows', []):
            t.setRowCount(len(motors))
            for row in range(len(motors)):
                t.removeCellWidget(row, 4)
                t.removeCellWidget(row, 9)
            self.motor_buttons = {}
            self._motor_rows = list(motors)
            fit = True
        else:
            fit = False
        for row, (name, m) in enumerate(motors.items()):
            hw = m.get('hw', False)
            self._cell(t, row, 0, name, align=Qt.AlignLeft)
            self._cell(t, row, 1, str(m.get('id', '')))
            self._cell(t, row, 2, m.get('model', ''))
            self._cell(t, row, 3, ', '.join(m.get('joints', [])), align=Qt.AlignLeft)

            torque_btn, reboot_btn = self._motor_widgets(name, m)
            if t.cellWidget(row, 4) is not torque_btn:
                t.setCellWidget(row, 4, torque_btn)
            torque = m.get('torque')
            torque_btn.setText('?' if torque is None else ('ON' if torque else 'OFF'))
            torque_btn.setToolTip('Click to switch torque ' + ('OFF' if torque else 'ON (holds where it is)')
                                  + (' (Hiwonder: last command sent, not read back)' if hw else ''))
            color = GREEN if torque else GREY
            set_style(torque_btn, f'QPushButton {{ color: white; background: {color}; '
                                     'font-weight: bold; border-radius: 3px; margin: 2px 6px; }'
                                     'QPushButton:disabled { background: #bdbdbd; }')
            torque_btn.setEnabled(live and m.get('ok', False))

            if hw:   # Hiwonder servos: position only
                for col in (5, 6, 7):
                    self._cell(t, row, col, '—')
                self._cell(t, row, 8, 'ok' if m.get('ok') else 'no reading',
                                       'ok' if m.get('ok') else 'bad')
                self._cell(t, row, 9, '—')
                continue

            temp = m.get('temperature')
            self._cell(t, row, 5, fmt(temp, 0), None if temp is None else
                                   ('bad' if temp >= TEMP_HOT else 'warn' if temp >= TEMP_WARN else 'ok'))
            volt = m.get('voltage')
            self._cell(t, row, 6, fmt(volt), None if volt is None else
                                   ('ok' if VOLT_MIN <= volt <= VOLT_MAX else 'bad'))
            load = m.get('load_pct')
            tip = f"{m['current_ma']:+d} mA" if 'current_ma' in m else None
            self._cell(t, row, 7, '—' if load is None else f'{load:+.1f}',
                                   'warn' if load is not None and abs(load) >= LOAD_WARN else None, tip=tip)
            err = m.get('error_text', '')
            if err:
                self._cell(t, row, 8, err, 'bad', tip='Press Reboot to clear it')
            elif not m.get('ok'):
                self._cell(t, row, 8, 'no answer', 'bad')
            else:
                self._cell(t, row, 8, 'ok', 'ok')
            if t.cellWidget(row, 9) is not reboot_btn:
                t.setCellWidget(row, 9, reboot_btn)
            reboot_btn.setEnabled(live)
            set_style(reboot_btn, f'QPushButton {{ color: white; background: {RED}; '
                                     'font-weight: bold; border-radius: 3px; margin: 2px 6px; }'
                                     if err else 'QPushButton { margin: 2px 6px; }')
        if fit:
            self._fit_columns(t, skip=(4, 8, 9))

    def _refresh_log(self):
        for seq, t, level, node, text in list(self.listener.log):
            if seq <= self.log_shown:
                continue
            self.log_shown = seq
            color = RED if level >= 40 else ORANGE if level >= 30 else 'black'
            stamp = time.strftime('%H:%M:%S', time.localtime(t))
            safe = text.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
            self.log_view.appendHtml(
                f'<span style="color:{color}">{stamp} [{LEVEL.get(level, level)}] '
                f'[{node}] {safe}</span>')


def main(args=None):
    rclpy.init(args=args)
    listener = StatusListener()
    executor = SingleThreadedExecutor()
    executor.add_node(listener)

    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass

    thread = threading.Thread(target=spin, daemon=True)
    thread.start()

    app = QApplication(sys.argv)
    win = RobotGui(listener)
    win.show()
    # Ctrl-C in the terminal / the launch stopping: close without asking, and
    # stop a MoveIt started from the window (it is in its own process group, so
    # the launch's Ctrl-C does not reach it)
    def quit_now(*_):
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        win.moveit.stop_and_wait()
        app.quit()
    signal.signal(signal.SIGINT, quit_now)
    signal.signal(signal.SIGTERM, quit_now)
    tick = QTimer()
    tick.timeout.connect(lambda: None)   # lets Python handle signals while Qt runs
    tick.start(200)
    code = app.exec_()
    win.home.stop()
    win.moveit.stop_and_wait()

    executor.shutdown()
    listener.destroy_node()
    rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
