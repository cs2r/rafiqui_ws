#!/usr/bin/env python3
"""Read and move the motors of the Rafiqui robot. No ROS in this file."""

import fcntl
import json
import os
import sys
import time

from dynamixel_sdk import COMM_SUCCESS, GroupSyncRead, GroupSyncWrite, PacketHandler, PortHandler
from serial.tools import list_ports
import xarm

# Control table addresses (the same on the MX, ME, XM and XE motors)
CURRENT_LIMIT_ADD = 38          # XM / XE only
TORQUE_ENABLE_ADD = 64
HARDWARE_ERROR_STATUS_ADD = 70
GOAL_POSITION_ADD = 116
PRESENT_LOAD_ADD = 126          # load on MX / ME, current on XM / XE
PRESENT_POSITION_ADD = 132
PRESENT_VOLTAGE_ADD = 144
PRESENT_TEMPERATURE_ADD = 146

TORQUE_ENABLE = 1
TORQUE_DISABLE = 0

BOARD_TIME = 0.025              # seconds between two messages to the Hiwonder board
BOARD_GROUP = 16                # servos in one message (it has only 64 bytes)
BOARD_WAIT = 1000               # ms: the board needs 250 for every servo that does not answer

REBOOT_TIME = 0.6               # seconds a Dynamixel needs to restart
TURN = 4096                     # positions in one turn of a Dynamixel
U2D2_USB_ID = (0x0403, 0x6014)  # the USB adapter of the Dynamixels

# Bits of the Hardware Error Status register
HARDWARE_ERROR_BITS = {
    0: 'input voltage',
    2: 'overheating',
    3: 'motor encoder',
    4: 'electrical shock',
    5: 'overload',
}

# model: (lowest position, highest position, degrees from 0 to the highest position)
# ME and XE are motors in multi-turn mode.
position_range = {
    'MX': (0, 4095, 360.0),
    'XM': (0, 4095, 360.0),
    'ME': (-12288, 12287, 1080.0),
    'XE': (-12288, 12287, 1080.0),
    'HX-35': (0, 999, 360.0),
    'HX-12': (0, 999, 240.0),
}


# ---------------------------------------------------------------- functions

def is_dynamixel(model):
    return model.startswith(('MX', 'ME', 'XM', 'XE'))


def model_range(model):
    for prefix in position_range:
        if model.startswith(prefix):
            return position_range[prefix]
    raise ValueError(f"Unknown motor model '{model}'")


def position_to_degree(position, model):
    """Motor position -> motor degrees (position 0 is -max_deg / 2)."""
    min_pos, max_pos, max_deg = model_range(model)
    return max_deg * position / max_pos - max_deg / 2


def degree_to_position(degree, model):
    """Motor degrees -> motor position, kept inside the range of the motor."""
    min_pos, max_pos, max_deg = model_range(model)
    position = round(max_pos * (degree + max_deg / 2) / max_deg)
    return min(max(position, min_pos), max_pos)


def describe_hardware_error(status):
    names = [name for bit, name in HARDWARE_ERROR_BITS.items() if status & (1 << bit)]
    return ', '.join(names) or f'unknown ({status})'


def load_config(path):
    with open(path) as file:
        return json.load(file)


def lock_robot(port):
    """Allow only one driver at a time. The lock ends when the program ends."""
    path = '/tmp/rafiqui-' + os.path.basename(port) + '.lock'
    fd = os.open(path, os.O_RDONLY | os.O_CREAT, 0o644)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        os.close(fd)
        raise RuntimeError(f'Another Rafiqui driver is already using {port}. Stop it first.')
    return fd


def find_port(port):
    """After a USB problem /dev/ttyUSB0 can come back as /dev/ttyUSB1: find it."""
    if not os.path.exists(port):
        for info in list_ports.comports():
            if (info.vid, info.pid) == U2D2_USB_ID:
                return info.device
    return port


def elbow_to_motors(elbow, forearm):
    """Elbow and forearm degrees -> degrees of the motors elbow_1 and elbow_2."""
    return -elbow - forearm, elbow - forearm


def motors_to_elbow(p1, p2):
    """Degrees of the motors elbow_1 and elbow_2 -> elbow and forearm degrees."""
    return (p2 - p1) / 2, -(p1 + p2) / 2


# ---------------------------------------------------------------- one motor

class Motor:
    """What the Dynamixel and Hiwonder motors have in common."""

    def __init__(self, controller, name, motor_id, model, offset, orientation, gear_ratio):
        self.controller = controller
        self.name = name
        self.id = motor_id
        self.model = model
        self.offset = offset
        self.orientation = 1 if orientation == 'direct' else -1
        self.gear_ratio = gear_ratio
        self.torque_on = False      # the last torque we sent or read
        self.problem = ''

    def to_joint(self, position):
        """Motor position -> joint degrees."""
        degree = position_to_degree(position, self.model)
        return (degree * self.orientation - self.offset) / self.gear_ratio

    def to_motor(self, goal):
        """Joint degrees -> motor position."""
        degree = (goal * self.gear_ratio + self.offset) * self.orientation
        return degree_to_position(degree, self.model)

    def hold(self):
        """Torque on, exactly where the motor is now."""
        position = self.get_position()
        return position is not None and self.set_position(position)

    def report(self, problem):
        """Print a problem once, not every time it is seen."""
        if problem and problem != self.problem:
            print(f'{self.name}: {problem}')
        self.problem = problem


class DXMotor(Motor):
    """One Dynamixel motor."""

    def __init__(self, *args):
        super().__init__(*args)
        self.multi_turn = self.model.startswith(('ME', 'XE'))
        self.lost_turns = 0         # see find_lost_turns()
        self.last_position = None
        self.current_limit = None   # XM / XE only

    def to_joint(self, position):
        self.last_position = position + self.lost_turns
        return super().to_joint(self.last_position)

    def to_motor(self, goal):
        return super().to_motor(goal) - self.lost_turns

    def find_lost_turns(self):
        """
        Correct the position of a multi-turn motor after a restart.

        A restart makes the motor forget its turns. Compare with the last position
        we know: the difference, in whole turns, is what it forgot.
        Return False if the motor does not answer.
        """
        position = self.read(PRESENT_POSITION_ADD, 4)
        if self.multi_turn and position is not None and self.last_position is not None:
            self.lost_turns = round((self.last_position - position) / TURN) * TURN
        return position is not None

    def read_bytes(self, address, size):
        """Read registers. None if the motor does not answer."""
        packet = self.controller.packet
        data, result, error = packet.readTxRx(self.controller.port, self.id, address, size)
        if result != COMM_SUCCESS:
            self.report(packet.getTxRxResult(result))
            return None
        # Error 128 only says "I have a hardware error", the data is still good
        if error not in (0, 128):
            self.report(packet.getRxPacketError(error))
            return None
        self.report('')
        return bytes(data)

    def read(self, address, size):
        """Read one register. None if the motor does not answer."""
        data = self.read_bytes(address, size)
        return None if data is None else int.from_bytes(data, 'little', signed=True)

    def write(self, address, size, value):
        """Write one register. True if the motor accepted it."""
        packet = self.controller.packet
        data = list(value.to_bytes(size, 'little', signed=True))
        result, error = packet.writeTxRx(self.controller.port, self.id, address, size, data)
        if result != COMM_SUCCESS:
            self.report(packet.getTxRxResult(result))
            return False
        if error != 0:
            self.report(packet.getRxPacketError(error))
            return False
        return True

    def get_position(self):
        """Joint degrees, or None if the motor does not answer."""
        position = self.read(PRESENT_POSITION_ADD, 4)
        return None if position is None else self.to_joint(position)

    def set_position(self, GOAL):
        # Goal first, then torque: the motor must not jump to an old goal
        if not self.write(GOAL_POSITION_ADD, 4, self.to_motor(GOAL)):
            self.torque_on = False
            return False
        return self.torque_on or self.set_torque(TORQUE_ENABLE)

    def go_to_pos(self, pos, nbr_steps=100):
        """Move slowly to pos: one small step every 10 ms."""
        start = self.get_position()
        if start is None:
            return False
        for step in range(1, nbr_steps + 1):
            if not self.set_position(start + (pos - start) * step / nbr_steps):
                return False
            time.sleep(0.01)
        return True

    def set_torque(self, torque):
        done = self.write(TORQUE_ENABLE_ADD, 1, torque)
        self.torque_on = done and torque == TORQUE_ENABLE
        return done

    def release(self):
        # Try twice. A motor with a hardware error has already switched its torque off
        return (self.set_torque(TORQUE_DISABLE) or self.set_torque(TORQUE_DISABLE)
                or bool(self.read_hardware_error()))

    def read_status(self):
        """Read all the data of the motor in one message, or None if it does not answer."""
        start = TORQUE_ENABLE_ADD
        data = self.read_bytes(start, PRESENT_TEMPERATURE_ADD + 1 - start)
        if data is None:
            return None

        def value(address, size):
            return int.from_bytes(data[address - start:address - start + size],
                                  'little', signed=True)

        error = value(HARDWARE_ERROR_STATUS_ADD, 1)
        self.torque_on = value(TORQUE_ENABLE_ADD, 1) == 1 and error == 0
        load = value(PRESENT_LOAD_ADD, 2) / 10
        if self.model.startswith(('XM', 'XE')):     # it is a current: compare with the limit
            if not self.current_limit:
                self.current_limit = self.read(CURRENT_LIMIT_ADD, 2)
            load = 1000 * load / self.current_limit if self.current_limit else 0.0
        return {
            'position': self.to_joint(value(PRESENT_POSITION_ADD, 4)),  # joint degrees
            'torque_on': self.torque_on,
            'error': error,                                             # 0 = OK
            'load': load,                                               # %
            'voltage': value(PRESENT_VOLTAGE_ADD, 2) / 10,              # V
            'temperature': value(PRESENT_TEMPERATURE_ADD, 1),           # deg C
        }

    def get_load(self):
        """Load in %, or None if the motor does not answer."""
        status = self.read_status()
        return None if status is None else status['load']

    def read_hardware_error(self):
        """0 = OK, None = no answer. A motor with an error stays off until a reboot."""
        status = self.read(HARDWARE_ERROR_STATUS_ADD, 1)
        if status:
            self.torque_on = False
        return status

    def reboot(self, wait=True):
        """
        Restart the motor to clear its error. Torque is off after it.

        wait=False: the caller waits REBOOT_TIME and then calls find_lost_turns().
        """
        self.get_position()         # for find_lost_turns()
        packet = self.controller.packet
        result, error = packet.reboot(self.controller.port, self.id)
        self.torque_on = False
        if result != COMM_SUCCESS:
            self.report(packet.getTxRxResult(result))
        elif wait:
            time.sleep(REBOOT_TIME)
            self.find_lost_turns()
        return result == COMM_SUCCESS


class HWMotor(Motor):
    """One Hiwonder servo (wrists, hands and neck)."""

    def get_position(self):
        """Joint degrees, or None if the servo does not answer."""
        position = self.controller.read([self.id]).get(self.id)
        return None if position is None else self.to_joint(position)

    def set_position(self, GOAL, duration=100):
        """Move to GOAL in duration milliseconds."""
        self.controller.move({self.id: self.to_motor(GOAL)}, duration)
        self.torque_on = True
        return True

    def release(self):
        self.controller.release([self.id])
        self.torque_on = False
        return True


# ---------------------------------------------------------------- groups of motors

class Joint:
    """A group from the config file, for example robot.r_hand.index_1."""

    def __init__(self, name, parts):
        self.name = name
        self.parts = parts
        for part_name, part in parts.items():
            setattr(self, part_name, part)

    def release(self):
        done = True
        for part in self.parts.values():
            if not part.release():      # keep going: release all the others
                done = False
        return done


class ElbowForearm(Joint):
    """The elbow and the forearm: two motors that move the two joints together."""

    def set_position(self, ELBOW_GOAL, FOREARM_GOAL):
        goal_1, goal_2 = elbow_to_motors(ELBOW_GOAL, FOREARM_GOAL)
        done_1 = self.elbow_1.set_position(goal_1)
        done_2 = self.elbow_2.set_position(goal_2)
        return done_1 and done_2

    def get_position(self):
        """(elbow, forearm) in degrees, or (None, None)."""
        p1 = self.elbow_1.get_position()
        p2 = self.elbow_2.get_position()
        if p1 is None or p2 is None:
            return None, None
        return motors_to_elbow(p1, p2)

    def set_torque(self, torque):
        done_1 = self.elbow_1.set_torque(torque)
        done_2 = self.elbow_2.set_torque(torque)
        return done_1 and done_2

    def reboot(self):
        done_1 = self.elbow_1.reboot()
        done_2 = self.elbow_2.reboot()
        return done_1 and done_2


# ---------------------------------------------------------------- the robot

class Controller:
    """The serial port of the Dynamixel motors."""

    def __init__(self, port, protocol, baudrate):
        self.name = port
        self.baudrate = baudrate
        self.packet = PacketHandler(protocol)
        self.port = None
        self.open_port()

    def open_port(self):
        """Open the port, or open it again after a USB problem."""
        try:
            if self.port is not None:
                self.port.closePort()
        except Exception:
            pass                    # the USB cable is already gone
        # Always a new PortHandler: the old one can stay "busy" after a USB problem
        self.port = PortHandler(find_port(self.name))
        try:
            opened = self.port.openPort() and self.port.setBaudRate(self.baudrate)
        except OSError as e:
            raise RuntimeError(f'Failed to open {self.name}: {e}') from None
        if not opened:
            raise RuntimeError(f'Failed to open {self.name}')


class Board:
    """
    The USB board of the Hiwonder servos.

    It handles one message every 20 ms and remembers only the newest one: a message that
    is sent too early deletes the one before it. So every message waits for its turn, and
    one message is for many servos.
    """

    def __init__(self):
        self.usb = xarm.Controller('USB')
        self.last_time = 0.0

    def close(self):
        self.usb._device.close()

    def send(self, function, *args, **kwargs):
        time.sleep(max(0.0, self.last_time + BOARD_TIME - time.monotonic()))
        function(*args, **kwargs)
        self.last_time = time.monotonic()

    def read(self, ids):
        """Read servos: {id: position}, only of the servos that answer."""
        positions = {}
        for group in self.groups(ids):
            while self.usb._device.read(64, 0):     # throw away late answers
                pass
            command = self.usb.CMD_GET_SERVO_POSITION
            self.send(self.usb._send, command, bytearray([len(group)] + group))
            for _ in range(3):
                # answer: 0x55 0x55 length command count, then id low high of every servo
                answer = self.usb._device.read(64, BOARD_WAIT)
                if not answer:
                    break
                found = {answer[i]: answer[i + 1] + 256 * answer[i + 2]
                         for i in range(5, 5 + 3 * answer[4], 3)}
                if answer[3] == command and set(found) <= set(group):
                    positions.update(found)
                    break
        return {i: position for i, position in positions.items() if position <= 1000}

    def move(self, goals, duration):
        """Move servos: goals is {id: position}, duration is in milliseconds."""
        for group in self.groups(goals):
            self.send(self.usb.setPosition, [[i, goals[i]] for i in group], duration=duration)

    def release(self, ids):
        """Torque off. The board does not confirm it, so send it twice."""
        for group in 2 * self.groups(ids):
            self.send(self.usb.servoOff, group)

    def groups(self, ids):
        ids = list(ids)
        return [ids[i:i + BOARD_GROUP] for i in range(0, len(ids), BOARD_GROUP)]


class Robot:

    def __init__(self, config):
        self.motors = {}        # name: motor, the motors that answered
        self.missing = {}       # name: motor, the motors that did not

        config = load_config(config)
        self.groups = config['motorgroups']
        port = config['controller']['port']
        self.lock = lock_robot(port)
        self.DXcontroller = Controller(port, config['controller']['protocol'],
                                       config['controller']['baudrate'])
        try:
            self.HWcontroller = Board()
        except Exception as e:
            self.HWcontroller = None
            print(f'WARNING: no Hiwonder board ({e}): wrists, hands and neck are off. '
                  'Connect it, then start the driver again')

        for name, param in config['motors'].items():
            self.add_motor(name, param)
        for name, motor_names in self.groups.items():
            self.add_group(name, motor_names)

        if self.missing:
            print('Missing motors:', ', '.join(self.missing))
        print('Robot is READY')

    def add_motor(self, name, param):
        """Create a motor. It becomes robot.<name> if it answers."""
        dynamixel = is_dynamixel(param['model'])
        motor_class = DXMotor if dynamixel else HWMotor
        controller = self.DXcontroller if dynamixel else self.HWcontroller
        motor = motor_class(controller, name, param['id'], param['model'], param['offset'],
                            param['orientation'], param['gear_ratio'])
        if self.check_motor(motor):
            self.motors[name] = motor
            setattr(self, name, motor)
        else:
            self.missing[name] = motor

    def add_group(self, name, motor_names):
        """Create a group. It becomes robot.<name>, without the missing motors."""
        parts = {}
        for motor_name in motor_names:
            if hasattr(self, motor_name):
                # r_index_1 is robot.r_hand.index_1
                part_name = motor_name[2:] if motor_name[:2] in ('r_', 'l_') else motor_name
                parts[part_name] = getattr(self, motor_name)
        if name.endswith('elbow_forearm'):
            if len(parts) == 2:     # it needs both motors
                setattr(self, name, ElbowForearm(name, parts))
        else:
            setattr(self, name, Joint(name, parts))

    def find(self, name):
        """Return the motors of 'all', of a group ('r_hand') or of one motor."""
        if name == 'all':
            return list(self.motors.values())
        if name in self.groups:
            return [motor for part in self.groups[name] for motor in self.find(part)]
        return [self.motors[name]] if name in self.motors else []

    def reconnect_dx(self):
        """
        Open the Dynamixel port again. An error means: not back yet.

        The motors may have lost their power: call find_lost_turns() on each one after it.
        """
        self.DXcontroller.open_port()

    def reconnect_hw(self):
        """Open the Hiwonder board again. An error means: not back yet."""
        try:
            self.HWcontroller.close()
        except Exception:
            pass                            # the USB cable is already gone
        self.HWcontroller = Board()
        for motor in self.motors.values():
            if isinstance(motor, HWMotor):
                motor.controller = self.HWcontroller

    def check_motor(self, motor):
        """Return True if the motor is there."""
        if isinstance(motor, HWMotor):
            return self.HWcontroller is not None
        model, result, error = self.DXcontroller.packet.ping(self.DXcontroller.port, motor.id)
        return result == COMM_SUCCESS

    def read_many_dx(self, names=None):
        """Read many Dynamixels in one message: {name: joint degrees or None}."""
        if names is None:
            names = [m.name for m in self.motors.values() if isinstance(m, DXMotor)]
        motors = [self.motors[name] for name in names]
        reader = GroupSyncRead(self.DXcontroller.port, self.DXcontroller.packet,
                               PRESENT_POSITION_ADD, 4)
        for motor in motors:
            reader.addParam(motor.id)
        if reader.txRxPacket() != COMM_SUCCESS:
            # One silent motor stops the whole message: ask them one by one
            return {motor.name: motor.get_position() for motor in motors}
        positions = {}
        for motor in motors:
            value = reader.getData(motor.id, PRESENT_POSITION_ADD, 4)
            position = int.from_bytes(value.to_bytes(4, 'little'), 'little', signed=True)
            positions[motor.name] = motor.to_joint(position)
        return positions

    def write_many_dx(self, goals):
        """Move many Dynamixels in one message. goals: {name: joint degrees}."""
        if not goals:
            return True
        writer = GroupSyncWrite(self.DXcontroller.port, self.DXcontroller.packet,
                                GOAL_POSITION_ADD, 4)
        for name, goal in goals.items():
            motor = self.motors[name]
            position = motor.to_motor(goal)
            writer.addParam(motor.id, list(position.to_bytes(4, 'little', signed=True)))
        if writer.txPacket() != COMM_SUCCESS:
            print('write_many_dx failed')
            return False
        # Goals first, then torque, like DXMotor.set_position()
        done = True
        for name in goals:
            motor = self.motors[name]
            if not motor.torque_on and not motor.set_torque(TORQUE_ENABLE):
                done = False
        return done

    def read_many_hw(self, names):
        """Read many Hiwonder servos: {name: joint degrees or None}."""
        motors = [self.motors[name] for name in names]
        found = self.HWcontroller.read([motor.id for motor in motors])
        return {motor.name: motor.to_joint(found[motor.id]) if motor.id in found else None
                for motor in motors}

    def write_many_hw(self, goals, duration):
        """Move many Hiwonder servos. goals: {name: joint degrees}, duration in ms."""
        motors = [self.motors[name] for name in goals]
        self.HWcontroller.move({motor.id: motor.to_motor(goals[motor.name])
                                for motor in motors}, duration)
        for motor in motors:
            motor.torque_on = True

    def hold(self, motors):
        """Torque on, where the motors are now. Return the names that failed."""
        failed = [m.name for m in motors if isinstance(m, DXMotor) and not m.hold()]
        servos = [m.name for m in motors if isinstance(m, HWMotor)]
        if servos:
            positions = self.read_many_hw(servos)
            failed += [name for name in servos if positions[name] is None]
            self.write_many_hw({name: position for name, position in positions.items()
                                if position is not None}, 100)
        return failed

    def release(self, motors):
        """Torque off. Return the names that failed."""
        failed = [m.name for m in motors if isinstance(m, DXMotor) and not m.release()]
        servos = [m for m in motors if isinstance(m, HWMotor)]
        if servos:
            self.HWcontroller.release([servo.id for servo in servos])
            for servo in servos:
                servo.torque_on = False
        return failed

    def release_all(self):
        """Torque off on every motor. Return the names that may still be on."""
        failed = []
        groups = [[m] for m in self.motors.values() if isinstance(m, DXMotor)]
        groups.append([m for m in self.motors.values() if isinstance(m, HWMotor)])
        for motors in groups:
            try:
                failed += self.release(motors)
            except Exception as e:          # keep going: release all the others
                print(f'{motors[0].name}: {e}')
                failed += [motor.name for motor in motors]
        if failed:
            print('WARNING: torque may still be ON:', ', '.join(failed))
        else:
            print('all motors released')
        return failed


if __name__ == '__main__':
    # Only reads: nothing moves
    robot = Robot(sys.argv[1] if len(sys.argv) > 1 else 'config/config.json')
    for name, motor in robot.motors.items():
        position = motor.get_position()
        print(f'{name:14}', 'no answer' if position is None else f'{position:8.2f} deg')
