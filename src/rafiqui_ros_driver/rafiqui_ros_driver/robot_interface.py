#!/usr/bin/env python3
"""
A window that shows the robot. It never uses the USB: everything comes from the topics.

It listens to:
  /joint_states   the angles of the robot joints
  /motor_status   the data of all the motors
  /rosout         the messages of the driver

Its buttons send:
  /torque_on, /torque_off   the name of a part, for example right_arm
  /stop_all                 stop the driver, and everything that was launched with it
"""

import math
import signal
import sys
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from PyQt5.QtCore import QTimer
from PyQt5.QtGui import QColor
from PyQt5.QtWidgets import (QAbstractItemView, QApplication, QGridLayout, QHeaderView, QLabel,
                             QMessageBox, QPushButton, QTableWidget, QTableWidgetItem, QWidget)
from rcl_interfaces.msg import Log
import rclpy
from rclpy.logging import LoggingSeverity
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String

NO_DATA_TIME = 3.0      # seconds without /motor_status: the driver is not running
WARM, HOT = 60, 70      # degrees C: orange and red (the motors switch off at 80)

PARTS = {'Chest': 'chest', 'Right arm': 'right_arm', 'Left arm': 'left_arm',
         'Neck': 'neck', 'All': 'all'}      # text of the button: name for the driver

GREEN, ORANGE, RED = QColor('#c8e6c9'), QColor('#ffcc80'), QColor('#ef9a9a')
BLUE, WHITE = QColor('#bbdefb'), QColor('#ffffff')


def with_unit(value, unit):
    """Make the text of one value, for example '45.0' and '°'."""
    if value is None:
        return '-'
    return ('0.0' if value == '-0.0' else value) + unit


class Table(QTableWidget):
    """A table with one row for each name."""

    def __init__(self, titles):
        super().__init__(0, len(titles))
        self.rows = {}          # name: number of its row
        self.setHorizontalHeaderLabels(titles)
        self.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
        if 'State' in titles:   # its text can be long, for example 'no answer'
            self.horizontalHeader().setSectionResizeMode(1, QHeaderView.ResizeToContents)
        self.verticalHeader().hide()
        self.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.setSelectionMode(QAbstractItemView.NoSelection)

    def show_row(self, name, texts, colors={}):
        """Write the row of this name. colors is {column number: color}."""
        if name not in self.rows:
            self.rows[name] = self.rowCount()
            self.insertRow(self.rows[name])
        for column, text in enumerate([name] + texts):
            item = QTableWidgetItem(text)
            item.setForeground(QColor('#000000'))
            item.setBackground(colors.get(column, WHITE))
            self.setItem(self.rows[name], column, item)


class RobotInterface(QWidget):

    def __init__(self):
        super().__init__()
        self.setWindowTitle('Rafiqui robot')
        self.resize(1300, 810)
        self.driver_text = QLabel()
        self.message_text = QLabel(wordWrap=True)
        self.show_message('No message yet', WHITE)
        self.joints = Table(['Joint', 'Angle'])
        self.motors = Table(['Motor', 'State', 'Angle', 'Torque', 'Load', 'Temp.', 'Voltage'])
        self.servos = Table(['Servo', 'State', 'Angle', 'Torque sent'])

        self.node = rclpy.create_node('robot_interface')
        self.node.create_subscription(JointState, '/joint_states', self.joints_cb, 10)
        self.node.create_subscription(DiagnosticArray, '/motor_status', self.motors_cb, 10)
        self.node.create_subscription(Log, '/rosout', self.message_cb, 10)
        self.buttons = self.make_buttons()

        self.stopping = False           # True: close the window when the driver has stopped
        self.stop_pub = self.node.create_publisher(Empty, '/stop_all', 10)
        stop_button = QPushButton('SHUTDOWN')
        stop_button.setStyleSheet('padding: 8px; font-weight: bold; color: white; '
                                  'background: #c62828')
        stop_button.clicked.connect(self.stop_all)

        layout = QGridLayout(self)
        layout.addWidget(self.driver_text, 0, 0, 1, 2)
        layout.addWidget(stop_button, 0, 2)
        layout.addWidget(self.buttons, 1, 0, 1, 3)
        layout.addWidget(self.message_text, 2, 0, 1, 3)
        layout.addWidget(QLabel('Robot joints'), 3, 0)
        layout.addWidget(QLabel('Chest and arm motors'), 3, 1)
        layout.addWidget(QLabel('Wrist, hand and neck servos'), 3, 2)
        for column, (table, width) in enumerate(
                ((self.joints, 3), (self.motors, 7), (self.servos, 4))):
            layout.addWidget(table, 4, column)
            layout.setColumnStretch(column, width)

        self.last_time = 0.0            # when the last /motor_status came
        self.motors_text = ''
        self.timer = QTimer()
        self.timer.timeout.connect(self.update_window)
        self.timer.start(20)            # milliseconds

    def make_buttons(self):
        """Make two rows of torque buttons."""
        box = QWidget()
        grid = QGridLayout(box)
        rows = (('Torque on: hold', '/torque_on', BLUE),
                ('Torque off: the arms drop!', '/torque_off', ORANGE))
        for row, (text, topic, color) in enumerate(rows):
            grid.addWidget(QLabel(text), row, 0)
            publisher = self.node.create_publisher(String, topic, 10)
            for column, (part, name) in enumerate(PARTS.items()):
                button = QPushButton(part)
                button.setStyleSheet('QPushButton:enabled { padding: 6px; color: black; '
                                     f'background: {color.name()} }}')
                button.clicked.connect(
                    lambda _, publisher=publisher, name=name: publisher.publish(String(data=name)))
                grid.addWidget(button, row, column + 1)
        return box

    def stop_all(self):
        """Ask first, then stop the driver. The window closes after it."""
        answer = QMessageBox.question(
            self, 'Stop all programs',
            'This stops the driver, MoveIt, RViz and this window.\n\n'
            'All the motors are released: the ARMS DROP.\n\nStop all programs now?',
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        if answer == QMessageBox.Yes:
            self.show_message('Stopping ...', ORANGE)
            self.stop_pub.publish(Empty())
            self.stopping = True

    def message_cb(self, msg):
        """Show the messages of the driver, not those of the other nodes."""
        if msg.name == 'driver_node':
            color = (RED if msg.level >= LoggingSeverity.ERROR else
                     ORANGE if msg.level >= LoggingSeverity.WARN else WHITE)
            self.show_message(msg.msg, color)
            if color == RED:
                self.stopping = False       # stay open: this message is important

    def show_message(self, text, color):
        """Show the last message, with the time."""
        self.message_text.setText(f'{time.strftime("%H:%M:%S")}  {text}')
        self.message_text.setStyleSheet(f'padding: 6px; color: black; background: {color.name()}')

    def update_window(self):
        """Take the new messages, and check that the driver is still there."""
        for _ in range(5):              # one message each time
            rclpy.spin_once(self.node, timeout_sec=0)
        if self.stopping and self.node.count_publishers('/motor_status') == 0:
            QApplication.quit()             # the driver has stopped
        running = time.monotonic() - self.last_time < NO_DATA_TIME
        text = self.motors_text if running else 'No data. Is driver_node running?'
        good = running and not self.motors_text.startswith('Problem')
        self.driver_text.setText(text)
        self.driver_text.setStyleSheet('font-size: 16px; padding: 8px; color: black; '
                                       f'background: {(GREEN if good else RED).name()}')
        for table in (self.joints, self.motors, self.servos):
            table.setVisible(running)   # never show old values
        self.buttons.setEnabled(running)

    def joints_cb(self, msg):
        angles = dict(zip(msg.name, msg.position))
        for name in {**self.joints.rows, **angles}:
            if name in angles:
                self.joints.show_row(name, [with_unit(f'{math.degrees(angles[name]):.1f}', '°')])
            else:
                self.joints.show_row(name, ['no answer'], {1: RED})

    def motors_cb(self, msg):
        self.last_time = time.monotonic()
        problems = []
        for status in msg.status:
            data = {value.key: value.value for value in status.values}
            good = status.level == DiagnosticStatus.OK
            if not good:
                problems.append(f'{status.name} ({status.message})')
            torque = {'True': 'ON', 'False': 'off'}.get(data.get('torque_on'), '-')
            colors = {1: GREEN if good else RED, 3: BLUE if torque == 'ON' else WHITE}
            texts = [status.message, with_unit(data.get('position'), '°'), torque]
            if status.hardware_id == 'Hiwonder':
                self.servos.show_row(status.name, texts, colors)
                continue
            temperature = int(data.get('temperature', 0))
            colors[5] = RED if temperature >= HOT else ORANGE if temperature >= WARM else WHITE
            texts += [with_unit(data.get('load'), ' %'),
                      with_unit(data.get('temperature'), ' °C'),
                      with_unit(data.get('voltage'), ' V')]
            self.motors.show_row(status.name, texts, colors)
        self.motors_text = f'All {len(msg.status)} motors are OK'
        if problems:
            self.motors_text = 'Problem: ' + ', '.join(problems[:5])
        if len(problems) > 5:
            self.motors_text += f' and {len(problems) - 5} more'


def main():
    rclpy.init()
    signal.signal(signal.SIGINT, signal.SIG_DFL)    # Ctrl-C closes the window
    app = QApplication(sys.argv)
    window = RobotInterface()
    window.show()
    sys.exit(app.exec_())


if __name__ == '__main__':
    main()
