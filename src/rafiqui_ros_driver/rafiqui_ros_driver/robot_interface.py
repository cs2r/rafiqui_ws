#!/usr/bin/env python3
"""
A window that shows the robot. It never uses the USB: everything comes from the topics.

It listens to:
  /joint_states   the angles of the robot joints
  /motor_status   the data of all the motors
  /rosout         the messages of the driver

Its buttons send:
  /goal_command             the goal of one joint
  /torque_on, /torque_off   the name of a part, a joint or a motor, for example right_arm
  /reboot                   the name of one Dynamixel motor
  /stop_all                 stop the driver, and everything that was launched with it
"""

import html
import json
import math
import os
import signal
import sys
import time

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QColor, QFont
from PyQt5.QtWidgets import (QAbstractItemView, QApplication, QComboBox, QFrame, QGridLayout,
                             QGroupBox, QHBoxLayout, QHeaderView, QLabel, QMessageBox,
                             QPlainTextEdit, QProgressBar, QPushButton, QSlider, QTableWidget,
                             QTableWidgetItem, QTabWidget, QVBoxLayout, QWidget)
from rcl_interfaces.msg import Log
import rclpy
from rclpy.logging import LoggingSeverity
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String
import yaml

CONFIG = os.path.join(get_package_share_directory('rafiqui_ros_driver'), 'config')
NO_DATA_TIME = 3.0              # seconds without /motor_status: the driver is not running
WARM, HOT = 60, 70              # degrees C: orange and red (the motors switch off at 80)
LOW_VOLT, HIGH_VOLT = 11, 14    # the power supply has 12 V
HIGH_LOAD = 70                  # %

PARTS = {'Chest': 'chest', 'Right arm': 'right_arm', 'Left arm': 'left_arm',
         'Neck': 'neck', 'All': 'all'}      # text of the button: name for the driver

GREEN, ORANGE, RED, GREY, BLACK = '#2e7d32', '#ef6c00', '#c62828', '#757575', '#212121'
OK, WARNING, BAD = '#e8f5e9', '#fff3e0', '#ffebee'      # colors of the cells
NO_DATA, EMPTY = '#e0e0e0', '#ffffff'


def number(value):
    """Make the text of an angle, without '-0.0'."""
    text = '—' if value is None else f'{value:.1f}'
    return '0.0' if text == '-0.0' else text


def set_color(widget, color):
    """White text on this color. Only when it is new, because this is slow."""
    name = 'QPushButton:enabled' if isinstance(widget, QPushButton) else 'QLabel'
    style = (f'{name} {{ color: white; background: {color}; font-weight: bold; '
             'border-radius: 4px; padding: 4px 10px; }')
    if widget.styleSheet() != style:
        widget.setStyleSheet(style)


def make_table(titles, rows, wide):
    """Make a table. rows is a list of texts for each row, wide is the widest column."""
    table = QTableWidget(len(rows), len(titles))
    table.setHorizontalHeaderLabels(titles)
    table.verticalHeader().hide()
    table.setEditTriggers(QAbstractItemView.NoEditTriggers)
    table.setSelectionMode(QAbstractItemView.NoSelection)
    for row, texts in enumerate(rows):
        for column, text in enumerate(texts):
            item = QTableWidgetItem(text)
            left = titles[column] in ('Joint', 'Joints', 'Motor', 'Motors')
            item.setTextAlignment(Qt.AlignVCenter | (Qt.AlignLeft if left else Qt.AlignHCenter))
            item.setForeground(QColor('black'))
            item.setBackground(QColor(EMPTY))
            table.setItem(row, column, item)
    table.resizeColumnsToContents()
    table.horizontalHeader().setSectionResizeMode(wide, QHeaderView.Stretch)
    return table


def write(table, row, column, text, color=EMPTY):
    item = table.item(row, column)
    item.setText(text)
    item.setBackground(QColor(color))


class RobotInterface(QWidget):

    def __init__(self):
        super().__init__()
        self.setWindowTitle('Rafiqui robot')
        self.resize(1150, 820)
        with open(os.path.join(CONFIG, 'config.json')) as file:
            self.motors = json.load(file)['motors']     # motor name: id, model ...
        with open(os.path.join(CONFIG, 'joints.yaml')) as file:
            self.joints = yaml.safe_load(file)          # joint name: motor, sign, min and max
        for joint in self.joints.values():
            name = joint['motor']
            if name[2:] in ('elbow', 'forearm'):        # two motors move these two joints
                joint['motors'] = [name[:2] + 'elbow_1', name[:2] + 'elbow_2']
            else:
                joint['motors'] = [name]

        self.torque = {}            # motor name: True, False or None (no answer)
        self.faults = {}            # motor name: its problem
        self.positions = {}         # joint name: its last angle in degrees
        self.last_time = 0.0        # when the last /motor_status came
        self.joint_count = 0        # how many /joint_states came after it
        self.stopping = False       # True: close the window when the driver has stopped

        self.node = rclpy.create_node('robot_interface')
        self.goal_pub = self.node.create_publisher(JointState, '/goal_command', 10)
        self.torque_on_pub = self.node.create_publisher(String, '/torque_on', 10)
        self.torque_off_pub = self.node.create_publisher(String, '/torque_off', 10)
        self.reboot_pub = self.node.create_publisher(String, '/reboot', 10)
        self.stop_pub = self.node.create_publisher(Empty, '/stop_all', 10)
        self.node.create_subscription(JointState, '/joint_states', self.joints_cb, 10)
        self.node.create_subscription(DiagnosticArray, '/motor_status', self.motors_cb, 10)
        # TRANSIENT_LOCAL: also the messages from before the window was opened
        self.node.create_subscription(
            Log, '/rosout', self.message_cb,
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        self.torque_box = self.make_torque_box()
        self.goal_box = self.make_goal_box()
        self.joints_table = self.make_joints_table()
        self.motors_table = self.make_motors_table()
        self.log = QPlainTextEdit(readOnly=True)
        self.log.setFont(QFont('Monospace', 9))
        self.log.setMaximumBlockCount(1000)
        self.last_message = QLabel('No message yet')
        tabs = QTabWidget()
        tabs.addTab(self.joints_table, 'Joints')
        tabs.addTab(self.motors_table, 'Motors')
        tabs.addTab(self.log, 'Log')

        layout = QVBoxLayout(self)
        layout.addWidget(self.make_header())
        layout.addWidget(self.torque_box)
        layout.addWidget(self.goal_box)
        layout.addWidget(tabs, 1)
        layout.addWidget(self.last_message)

        self.timer = QTimer()
        self.timer.timeout.connect(self.update_window)
        self.timer.start(20)            # milliseconds

    # ------------------------------------------------------------ the parts of the window

    def make_header(self):
        """Make the top line: the state of the driver and the two big buttons."""
        box = QFrame()
        box.setFrameShape(QFrame.StyledPanel)
        title = QLabel('Rafiqui')
        title.setFont(QFont('Sans', 16, QFont.Bold))
        self.driver_badge, self.fault_badge, self.info = QLabel(), QLabel(), QLabel()
        self.info.setMinimumWidth(1)    # a long fault must not make the window wider
        self.release_button = QPushButton('Release all')
        self.release_button.setToolTip('Torque OFF on every motor: the arms go limp')
        self.release_button.clicked.connect(lambda: self.torque_off('all'))
        set_color(self.release_button, RED)
        self.shutdown_button = QPushButton('Shutdown')
        self.shutdown_button.setToolTip('Release all the motors and stop all the programs')
        self.shutdown_button.clicked.connect(self.shutdown)
        set_color(self.shutdown_button, BLACK)

        line = QHBoxLayout(box)
        line.addWidget(title)
        line.addSpacing(16)
        line.addWidget(self.driver_badge)
        line.addWidget(self.fault_badge)
        line.addSpacing(16)
        line.addWidget(self.info, 1)
        line.addWidget(self.release_button)
        line.addWidget(self.shutdown_button)
        return box

    def make_torque_box(self):
        """Make the buttons that switch a whole part of the robot on and off."""
        box = QGroupBox('Torque')
        grid = QGridLayout(box)
        rows = (('ON: hold', self.torque_on, GREEN), ('OFF: go limp', self.torque_off, GREY))
        for row, (text, function, color) in enumerate(rows):
            grid.addWidget(QLabel(text), row, 0)
            for column, (part, name) in enumerate(PARTS.items()):
                button = QPushButton(part)
                button.clicked.connect(lambda _, function=function, name=name: function(name))
                set_color(button, color)
                grid.addWidget(button, row, column + 1)
                grid.setColumnStretch(column + 1, 1)
        return box

    def make_goal_box(self):
        """Make the row for a goal: the list of the joints, a slider and the button Send."""
        box = QGroupBox('Goal: choose a joint, set the slider, then press Send')
        self.joint_list = QComboBox()
        self.joint_list.addItems(self.joints)
        self.joint_list.setCurrentIndex(-1)         # no joint is chosen at the start
        # Without this the list closes at once when the mouse button is released
        self.joint_list.setStyleSheet('QComboBox { combobox-popup: 0; }')
        self.joint_list.setMaxVisibleItems(20)
        self.slider = QSlider(Qt.Horizontal, enabled=False)
        self.send_button = QPushButton('Send', enabled=False)
        set_color(self.send_button, GREEN)
        self.low, self.high, self.goal = QLabel(), QLabel(), QLabel()
        self.goal.setFont(QFont('Sans', 12, QFont.Bold))
        self.goal.setAlignment(Qt.AlignCenter)
        self.goal.setFixedWidth(80)

        line = QHBoxLayout(box)
        for widget in (self.joint_list, self.low, self.slider, self.high, self.goal,
                       self.send_button):
            line.addWidget(widget, 1 if widget is self.slider else 0)
        self.joint_list.currentTextChanged.connect(self.choose_joint)
        self.slider.valueChanged.connect(lambda goal: self.goal.setText(f'{goal}°'))
        self.send_button.clicked.connect(self.send_goal)
        return box

    def make_joints_table(self):
        rows = []
        for name, joint in self.joints.items():
            model = self.motors[joint['motors'][0]]['model']
            kind = ('Elbow pair' if len(joint['motors']) == 2 else
                    'Hiwonder' if model.startswith('HX') else 'Dynamixel')
            rows.append([name, '—', '', f"{joint['min']:.1f}", f"{joint['max']:.1f}", '',
                         kind, ', '.join(joint['motors']), '—'])
        table = make_table(['Joint', 'Position (°)', 'Range', 'Min (°)', 'Max (°)', 'Torque',
                            'Type', 'Motors', 'Status'], rows, wide=8)
        table.setColumnWidth(2, 160)
        table.setColumnWidth(5, 80)
        for row, (name, joint) in enumerate(self.joints.items()):
            table.setCellWidget(row, 2, QProgressBar(textVisible=False))
            table.setCellWidget(row, 5, self.make_torque_button(name, joint['motors']))
        return table

    def make_motors_table(self):
        rows = []
        for name, motor in self.motors.items():
            joints = [j for j, joint in self.joints.items() if name in joint['motors']]
            rows.append([name, str(motor['id']), motor['model'], ', '.join(joints),
                         '', '—', '—', '—', '—', '—'])
        table = make_table(['Motor', 'ID', 'Model', 'Joints', 'Torque', 'Temp (°C)',
                            'Voltage (V)', 'Load (%)', 'Error', 'Reboot'], rows, wide=8)
        table.setColumnWidth(4, 80)
        table.setColumnWidth(9, 100)
        for row, (name, motor) in enumerate(self.motors.items()):
            table.setCellWidget(row, 4, self.make_torque_button(name, [name]))
            if not motor['model'].startswith('HX'):     # a Hiwonder servo has no reboot
                button = QPushButton('Reboot')
                button.clicked.connect(lambda _, name=name: self.reboot(name))
                table.setCellWidget(row, 9, button)
        return table

    def make_torque_button(self, name, motors):
        """Make the button in a table that shows and switches the torque of a joint or motor."""
        button = QPushButton('?')
        button.clicked.connect(lambda: self.switch_torque(name, motors))
        return button

    # ------------------------------------------------------------ the buttons

    def choose_joint(self, name):
        """Set the slider to the limits of this joint, and to the place where it is now."""
        low, high = math.ceil(self.joints[name]['min']), math.floor(self.joints[name]['max'])
        self.low.setText(f'{low}°')
        self.high.setText(f'{high}°')
        self.slider.setRange(low, high)             # whole degrees
        self.slider.setValue(round(self.positions.get(name, 0)))
        self.goal.setText(f'{self.slider.value()}°')
        self.slider.setEnabled(True)
        self.send_button.setEnabled(True)

    def send_goal(self):
        """Send the angle of the slider to the driver."""
        self.goal_pub.publish(JointState(name=[self.joint_list.currentText()],
                                         position=[math.radians(self.slider.value())]))

    def ask(self, title, text):
        """Ask before something can drop. The answer of the Enter key is No."""
        return QMessageBox.question(self, title, text, QMessageBox.Yes | QMessageBox.No,
                                    QMessageBox.No) == QMessageBox.Yes

    def torque_on(self, name):
        self.torque_on_pub.publish(String(data=name))

    def torque_off(self, name):
        text = f'Switch the torque OFF: {name}?\n\nIt goes limp and may drop.'
        if '_forearm_' in name:
            text += '\n\nThe elbow and the forearm share two motors: BOTH go limp.'
        if self.ask('Torque OFF', text):
            self.torque_off_pub.publish(String(data=name))

    def switch_torque(self, name, motors):
        if all(self.torque[motor] for motor in motors):
            self.torque_off(name)
        else:
            self.torque_on(name)

    def reboot(self, name):
        if self.ask('Reboot', f'Restart the motor {name}?\n\nThis clears its error, but its '
                              'torque goes OFF: it goes limp and may drop.'):
            self.reboot_pub.publish(String(data=name))

    def shutdown(self):
        """Ask first, then stop the driver. The window closes after it."""
        if self.ask('Shutdown', 'Stop the driver, MoveIt, RViz and this window?\n\n'
                                'All the motors are released: the ARMS DROP.'):
            self.show_message('Shutting down ...', ORANGE)
            self.stop_pub.publish(Empty())
            self.stopping = True

    # ------------------------------------------------------------ the data

    def joints_cb(self, msg):
        """Show the joints of the robot model."""
        self.joint_count += 1
        angles = dict(zip(msg.name, msg.position))
        for name in self.joints:
            if name in angles:
                self.show_joint(name, math.degrees(angles[name]))
            elif name.endswith('_Joint'):
                self.show_joint(name, None)

    def show_joint(self, name, angle):
        """Write the row of one joint. angle is None if it does not answer."""
        joint, row = self.joints[name], list(self.joints).index(name)
        if angle is not None:
            self.positions[name] = angle
        low, high = joint['min'], joint['max']
        faults = [motor for motor in joint['motors'] if motor in self.faults]
        if faults:
            status, color = 'FAULT: ' + ', '.join(faults), BAD
        elif angle is None:
            status, color = 'no answer', BAD
        elif not low - 1 <= angle <= high + 1:
            status, color = 'outside limits', WARNING
        else:
            status, color = 'ok', OK
        percent = 0 if angle is None else 100 * (angle - low) / (high - low)
        write(self.joints_table, row, 1, number(angle))
        self.joints_table.cellWidget(row, 2).setValue(round(min(max(percent, 0), 100)))
        write(self.joints_table, row, 8, status, color)

    def motors_cb(self, msg):
        """Show the motors, and the joints that are not in the robot model."""
        now = time.monotonic()
        if now - self.last_time > 0.9:          # after a button it comes earlier
            rate = self.joint_count / (now - self.last_time)
            self.info.setText(f'/joint_states {rate:.0f} Hz   |   {len(msg.status)} motors')
            self.joint_count = 0
        self.last_time = now
        self.faults = {status.name: status.message for status in msg.status
                       if status.level != DiagnosticStatus.OK}
        for status in msg.status:
            data = {value.key: value.value for value in status.values}
            self.show_motor(status.name, data)
            for name, joint in self.joints.items():
                if joint['motor'] == status.name and not name.endswith('_Joint'):
                    angle = data.get('position')    # a finger or the neck
                    self.show_joint(name, angle and float(angle) * joint['sign'])
        for row, joint in enumerate(self.joints.values()):
            self.show_torque(self.joints_table.cellWidget(row, 5), joint['motors'])

    def show_torque(self, button, motors):
        """Show the torque of a motor, or of the motors of a joint, on its button."""
        torques = [self.torque[motor] for motor in motors]
        if None in torques:
            text, color = '?', GREY
        elif all(torques):
            text, color = 'ON', GREEN
        elif any(torques):
            text, color = 'HALF', ORANGE        # only one motor of an elbow pair
        else:
            text, color = 'OFF', GREY
        button.setText(text)
        button.setEnabled(text != '?')
        set_color(button, color)

    def show_motor(self, name, data):
        """Write the row of one motor. data is empty if it does not answer."""
        table, row = self.motors_table, list(self.motors).index(name)
        self.torque[name] = data['torque_on'] == 'True' if data else None
        self.show_torque(table.cellWidget(row, 4), [name])
        if 'temperature' in data:               # a Hiwonder servo tells only its position
            temperature, voltage = int(data['temperature']), float(data['voltage'])
            load = float(data['load'])
            write(table, row, 5, data['temperature'],
                  BAD if temperature >= HOT else WARNING if temperature >= WARM else OK)
            write(table, row, 6, data['voltage'], OK if LOW_VOLT <= voltage <= HIGH_VOLT else BAD)
            write(table, row, 7, number(load), WARNING if abs(load) >= HIGH_LOAD else EMPTY)
        else:
            for column in (5, 6, 7):
                write(table, row, column, '—')
        fault = self.faults.get(name)
        write(table, row, 8, fault or 'ok', BAD if fault else OK)
        button = table.cellWidget(row, 9)
        if button:
            if fault and data:                  # it answers, but it has an error
                set_color(button, RED)
            elif button.styleSheet():
                button.setStyleSheet('')

    def message_cb(self, msg):
        """Show the messages of the driver, not those of the other nodes."""
        if msg.name == 'driver_node':
            color = (RED if msg.level >= LoggingSeverity.ERROR else
                     ORANGE if msg.level >= LoggingSeverity.WARN else BLACK)
            self.show_message(msg.msg, color, msg.stamp.sec)
            if color == RED:
                self.stopping = False       # stay open: this message is important

    def show_message(self, text, color, seconds=None):
        """Write a message in the Log tab, and the last one also below the tabs."""
        text = time.strftime('%H:%M:%S  ', time.localtime(seconds)) + text
        self.log.appendHtml(f'<span style="color:{color}">{html.escape(text)}</span>')
        self.last_message.setText(text)
        self.last_message.setStyleSheet(f'color: {color}; background: white; padding: 6px;')

    def update_window(self):
        """Take the new messages, and check that the driver is still there."""
        for _ in range(5):              # one message each time
            rclpy.spin_once(self.node, timeout_sec=0)
        if self.stopping and self.node.count_publishers('/motor_status') == 0:
            QApplication.quit()             # the driver has stopped
        running = time.monotonic() - self.last_time < NO_DATA_TIME
        if running:
            self.driver_badge.setText('DRIVER: RUNNING')
            names = list(self.faults)
            more = f' and {len(names) - 3} more' if len(names) > 3 else ''
            self.fault_badge.setText('FAULT: ' + ', '.join(names[:3]) + more if names else
                                     'NO FAULTS')
        else:
            self.driver_badge.setText('DRIVER: NO DATA' if self.last_time else 'DRIVER: WAITING')
            self.fault_badge.setText('FAULTS: ?')
            self.info.setText('Is driver_node running?')
        set_color(self.driver_badge, GREEN if running else RED if self.last_time else GREY)
        set_color(self.fault_badge, GREY if not running else RED if self.faults else GREEN)
        if self.torque_box.isEnabled() and not running:     # the driver has just stopped
            for table, column in ((self.joints_table, 8), (self.motors_table, 8)):
                for row in range(table.rowCount()):
                    write(table, row, column, 'no data', NO_DATA)
        for widget in (self.torque_box, self.goal_box, self.joints_table, self.motors_table,
                       self.release_button):
            widget.setEnabled(running)


def main():
    rclpy.init()
    signal.signal(signal.SIGINT, signal.SIG_DFL)    # Ctrl-C closes the window
    app = QApplication(sys.argv)
    window = RobotInterface()
    window.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
