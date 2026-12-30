#!/usr/bin/env python3

import time

from dynamixel_sdk import *
import xarm
import os
import json
import logging
import types
import numpy as np

logger = logging.getLogger(__name__)

if os.name == 'nt':
    import msvcrt


    def getch():
        return msvcrt.getch().decode()
else:
    import sys, tty, termios

    def getch():
        if sys.stdin.isatty():
            fd = sys.stdin.fileno()
            old_settings = termios.tcgetattr(fd)
            try:
                tty.setraw(fd)
                ch = sys.stdin.read(1)
            finally:
                termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
            return ch
        else:
            # Fallback for non-terminal environments
            return input("Press a key: ")

# Control table address
TORQUE_ENABLE_ADD = 64  # Control table address is different in Dynamixel model
GOAL_POSITION_ADD = 116
PRESENT_POSITION_ADD = 132
PRESENT_LOAD_ADD = 126
HARDWARE_ERROR_STATUS_ADD = 70
PRESENT_VOLTAGE_ADD = 144
CURRENT_LIMIT_ADD = 38       # XM/XE (EEPROM): 100 % load for Present Current
PRESENT_TEMPERATURE_ADD = 146

# Hardware Error Status bits (Protocol 2.0, X / MX(2.0) series)
HARDWARE_ERROR_BITS = {
    0: "input voltage",
    2: "overheating",
    3: "motor encoder",
    4: "electrical shock",
    5: "overload",
}


def describe_hardware_error(status):
    names = [name for bit, name in HARDWARE_ERROR_BITS.items() if status & (1 << bit)]
    return ", ".join(names) if names else f"unknown (0x{status:02x})"

# Protocol version
PROTOCOL_VERSION = 2.0  # See which protocol version is used in the Dynamixel

TORQUE_ENABLE = 1  # Value for enabling the torque
TORQUE_DISABLE = 0  # Value for disabling the torque


def hw_read_position(controller, servo_id, tries=3, timeout_ms=50):
    """Position (0..1000) of one Hiwonder servo, or None if it does not answer.

    xarm's getPosition() takes the first position reply it finds without
    checking which servo sent it. A reply that arrives after its 50 ms timeout
    stays in the USB buffer and is then returned for the NEXT servo asked, so
    every later reading belongs to the wrong servo. Here old replies are thrown
    away first and only a reply from servo_id is accepted."""
    if getattr(controller, '_is_serial', True):
        return controller.getPosition(servo_id)
    dev = controller._device
    while dev.read(64, 0):          # drop late replies to earlier requests
        pass
    controller._send(controller.CMD_GET_SERVO_POSITION, bytearray([1, servo_id]))
    for _ in range(tries):
        r = dev.read(64, timeout_ms)
        if not r:
            return None
        # 0x55 0x55 len cmd | count id pos_lo pos_hi
        if (len(r) >= 8 and r[0] == controller.SIGNATURE and r[1] == controller.SIGNATURE
                and r[3] == controller.CMD_GET_SERVO_POSITION and r[5] == servo_id):
            return r[7] * 256 + r[6]
    return None


def lock_robot(port):
    """Exclusive lock for the robot on this computer, keyed to the Dynamixel port.
    A second driver (or a second copy of this one) fails here before it opens
    the serial port or the Hiwonder board. The kernel drops the lock when the
    process exits, even after a crash, so it never needs cleaning up."""
    import fcntl
    path = os.path.join('/tmp', 'rafiqui-' + os.path.basename(port) + '.lock')
    fd = os.open(path, os.O_RDONLY | os.O_CREAT, 0o644)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        os.close(fd)
        raise RuntimeError(
            f"Another Rafiqui driver is already running and using {port} "
            f"(lock {path}). Stop it first (Ctrl-C in its terminal, or: pgrep -ax ros_driver)."
        ) from None
    return fd


def load_config(path):
    try:
        with open(path, 'r') as file:
            config_data = json.load(file)
    except FileNotFoundError:
        raise RuntimeError(f"Config file not found: {path}")
    except json.JSONDecodeError as e:
        raise RuntimeError(f"Failed to parse JSON config {path}: {e}")
    print("config data loaded successfully")
    return config_data


def to_signed(value, nbytes):
    """Convert an unsigned register value read from a Dynamixel to a signed int."""
    bits = 8 * nbytes
    if value >= 1 << (bits - 1):
        value -= 1 << bits
    return value


def set_torque(self, torque):
    if self.name in ["r_elbow_forearm", "l_elbow_forearm"]:
        self.elbow_1.set_torque(torque)
        self.elbow_2.set_torque(torque)
    elif self.name in ["r_hand", "l_hand", "neck"]:
        # Hiwonder servos have no torque-on command: they hold torque after the
        # next set_position(). So only torque-off does something here.
        if torque == TORQUE_DISABLE:
            for att_name in dir(self):
                motor = getattr(self, att_name)
                if isinstance(motor, Robot.HWMotor):
                    motor.release()


def set_position(self, ELBOW_GOAL, FOREARM_GOAL):
    if self.name in ["r_elbow_forearm", "l_elbow_forearm"]:
        self.elbow = ELBOW_GOAL
        self.forearm = -FOREARM_GOAL
        self.elbow_1.set_position(-self.elbow + self.forearm)
        self.elbow_2.set_position(self.elbow + self.forearm)
    elif self.name in ["r_hand", "l_hand", "neck"]:
        print("This joint does not has set_position() callback")


def get_position(self):
    if self.name in ["r_elbow_forearm", "l_elbow_forearm"]:
        p1 = self.elbow_1.get_position()
        p2 = self.elbow_2.get_position()
        if p1 is None or p2 is None:
            return None, None
        self.elbow = (p2 - p1) / 2
        self.forearm = (p1 + p2) / 2
        return self.elbow, self.forearm
    elif self.name in ["r_hand", "l_hand", "neck"]:
        print("This joint does not has get_position() callback")


def reboot(self):
    if self.name in ["r_elbow_forearm", "l_elbow_forearm"]:
        self.elbow_1.reboot()
        self.elbow_2.reboot()
    elif self.name in ["r_hand", "l_hand", "neck"]:
        print("This joint does not has reboot() callback")

def release(self):
    if self.name in ["r_elbow_forearm", "l_elbow_forearm"]:
        self.elbow_1.release()
        self.elbow_2.release()
    elif self.name in ["r_hand", "l_hand", "neck"]:
        set_torque(self, TORQUE_DISABLE)


def make_alias(robot, config):
    alias = config['motorgroups']
    # Create the alias for the motorgroups
    for alias_name in alias:
        motors = _motor_extractor(robot, alias, alias_name)
        if alias_name in ["r_elbow_forearm", "l_elbow_forearm"]:
            # Elbow and forearm are driven together by two motors; without both
            # the joint cannot work, so leave the group out.
            if not (hasattr(motors, "elbow_1") and hasattr(motors, "elbow_2")):
                logger.warning("%s not created: elbow_1/elbow_2 motor missing", alias_name)
                continue
            motors.set_torque = types.MethodType(set_torque, motors)
            motors.reboot = types.MethodType(reboot, motors)
            motors.release = types.MethodType(release, motors)
            motors.set_position = types.MethodType(set_position, motors)
            motors.get_position = types.MethodType(get_position, motors)
            motors.get_position()
        elif alias_name in ["r_hand", "l_hand"]:
            motors.set_torque = types.MethodType(set_torque, motors)
            motors.reboot = types.MethodType(reboot, motors)
            motors.release = types.MethodType(release, motors)
            motors.set_position = types.MethodType(set_position, motors)
            motors.get_position = types.MethodType(get_position, motors)
        setattr(robot, alias_name, motors)


def _motor_extractor(robot, alias, name):
    joint = Robot.Joint(name)

    if name not in alias:
        return [name]

    for key in alias[name]:
        # A motor that did not answer (or a group that was skipped) is not on
        # the robot: leave it out of the group instead of crashing.
        if not hasattr(robot, key):
            logger.warning("%s: %s is missing, left out of the group", name, key)
            continue
        setattr(joint, key if name == "neck" else key[2:], getattr(robot, key))
    return joint


position_range = {
    'MX': (0, 4096, 0, 360.0),
    'ME': (-12288, 12288, -1080.0, 1080.0),
    'XE': (-12288, 12288, -1080.0, 1080.0),
    'XM': (0, 4096, 0, 360.0),
    'HX-35': (0, 1000, 0, 360.0),
    'HX-12': (0, 1000, 0, 240.0)
}


# Dynamixel model prefixes: MX/XM = position mode (one turn), ME/XE = the same
# motors in extended position mode (multi-turn, reads 360 deg lower: use offset -360)
DX_PREFIXES = ('MX', 'XM', 'ME', 'XE')


def is_dynamixel(model):
    return model.startswith(DX_PREFIXES)


def _model_range(model):
    for prefix in ('MX', 'ME', 'XM', 'XE', 'HX-12', 'HX-35'):
        if model.startswith(prefix):
            return position_range[prefix]
    raise ValueError(f"Unknown motor model '{model}' (no entry in position_range)")


def dxl_to_degree(value, model):
    min_pos, max_pos, min_deg, max_deg = _model_range(model)

    return round(((max_deg * float(value)) / (max_pos - 1)) - (max_deg / 2), 2)


def degree_to_dxl(value, model):
    min_pos, max_pos, min_deg, max_deg = _model_range(model)

    pos = int(round((max_pos - 1) * ((max_deg / 2 + float(value)) / max_deg), 0))
    pos = min(max(pos, min_pos), max_pos - 1)

    return pos


class Robot:
    class Joint:
        def __init__(self, name):
            self.name = name
            if name in ["r_elbow_forearm", "l_elbow_forearm"]:
                self.elbow = 0
                self.forearm = 0


    class Controller:
        def __init__(self, port, protocol_version, baudrate):
            self.port = PortHandler(port)
            self.packet = PacketHandler(protocol_version)
            self.baudrate = baudrate

    def check_motor(self, motor_id):
        dxl_model_number, dxl_comm_result, dxl_error = self.DXcontroller.packet.ping(self.DXcontroller.port, motor_id)
        if dxl_comm_result != COMM_SUCCESS:
            print("%s" % self.DXcontroller.packet.getTxRxResult(dxl_comm_result).replace("[TxRxResult] ", ""),
                  "ID: %d" % motor_id)
        elif dxl_error != 0:
            print("%s" % self.DXcontroller.packet.getRxPacketError(dxl_error).replace("[RxPacketError] ", ""),
                  "ID: %d" % motor_id)
        else:
            # print("Successful connect to motor: %d" % motor_id)
            return 1

    def __init__(self, config):
        self.motors = {}
        self.missing = {}
        #self.alias = []

        config_data = load_config(config)
        DEVICENAME = config_data["controller"]["port"]
        PROTOCOL_VERSION = config_data["controller"]["protocol"]
        BAUDRATE = config_data["controller"]["baudrate"]

        # Only one driver per robot: take the lock before opening any device
        self._lock_fd = lock_robot(DEVICENAME)
        self.DXcontroller = self.Controller(DEVICENAME, PROTOCOL_VERSION, BAUDRATE)
        try:
            self.HWcontroller = xarm.Controller('USB')
        except Exception as e:
            # Let the arms run without the Hiwonder (hands/neck) board.
            self.HWcontroller = None
            print(f"WARNING: Hiwonder board not found ({e}); hand and neck servos disabled")

        self.open_port()
        for motor, motor_param in config_data["motors"].items():
            model = motor_param["model"]
            args = (motor, motor_param["id"], model, motor_param["offset"],
                    motor_param["orientation"], motor_param["gear_ratio"])
            if is_dynamixel(model):
                self.add_motor(*args, missing=not self.check_motor(motor_param["id"]))
            elif model.startswith("HX"):
                self.add_motor(*args, missing=self.HWcontroller is None)

        make_alias(self, config_data)
        if self.missing:
            print("Missing motors:", ", ".join(self.missing))
        print("Robot is READY")

    def open_port(self):
        if not self.DXcontroller.port.openPort():
            raise RuntimeError(f"Failed to open the port {self.DXcontroller.port.getPortName()}")
        print("Succeeded to open the port")
        if not self.DXcontroller.port.setBaudRate(self.DXcontroller.baudrate):
            raise RuntimeError(f"Failed to set baudrate {self.DXcontroller.baudrate}")
        return 1

    def add_motor(self, name, motor_id, model, offset, orientation, gear_ratio=1.0, missing=False):
        if is_dynamixel(model):
            motor = self.DXMotor(self.DXcontroller, motor_id, model, offset, orientation, gear_ratio, name)
        elif model.startswith("HX"):
            motor = self.HWMotor(self.HWcontroller, motor_id, model, offset, orientation, gear_ratio, name)
        else:
            motor = None
        if not missing:
            self.motors[name] = motor
            setattr(self, name, motor)
        else:
            self.missing[name] = motor
        return motor

    def release_all(self):
        for motor in self.motors.values():
            try:
                motor.release()
            except Exception as e:
                print(f"WARNING: could not release {motor.name}: {e}")
        print("all motors released")

    def reset_all(self):
        current_pos = []
        goal_pos = []
        motors = []
        for motor in self.motors.values():
            pos = motor.get_position()
            if pos is None:
                print(f"WARNING: cannot read {motor.name}, it is not reset")
                continue
            motors.append(motor)
            current_pos.append(pos)
            goal_pos.append(0)

        steps = np.linspace(current_pos, goal_pos, 50)
        for step in steps:
            for ndx, motor in enumerate(motors):
                motor.set_position(step[ndx])
            time.sleep(0.01)
        print("all motors reseated")
        time.sleep(0.5)
        self.release_all()

    def sync_read_dx(self, motors):
        """Read the joint position (deg) of several Dynamixel motors in one bus
        transaction. Returns {motor name: degrees, or None if it did not answer}."""
        ctrl = self.DXcontroller
        reader = GroupSyncRead(ctrl.port, ctrl.packet, PRESENT_POSITION_ADD, 4)
        for m in motors:
            reader.addParam(m.id)
        ok = reader.txRxPacket() == COMM_SUCCESS
        out = {}
        for m in motors:
            if ok and reader.isAvailable(m.id, PRESENT_POSITION_ADD, 4):
                out[m.name] = m.ticks_to_deg(reader.getData(m.id, PRESENT_POSITION_ADD, 4))
            else:
                out[m.name] = None
        return out

    def sync_write_dx(self, goals):
        """Send goal positions {DXMotor: joint degrees} in one bus transaction,
        then enable torque on any of those motors that has it off."""
        if not goals:
            return True
        ctrl = self.DXcontroller
        writer = GroupSyncWrite(ctrl.port, ctrl.packet, GOAL_POSITION_ADD, 4)
        for m, deg in goals.items():
            ticks = m.deg_to_ticks(deg) & 0xFFFFFFFF
            writer.addParam(m.id, list(ticks.to_bytes(4, 'little')))
        ok = writer.txPacket() == COMM_SUCCESS
        if not ok:
            print("sync write of goal positions failed")
            return False
        for m in goals:
            if not m.torque_on:
                m.set_torque(TORQUE_ENABLE)
        return True

    def hw_write(self, goals, duration):
        """Move several Hiwonder servos {HWMotor: joint degrees} with one USB
        message (one message per servo takes ~4 ms each)."""
        if not goals or self.HWcontroller is None:
            return
        servos = [[m.id, m.goal_to_servo(deg)] for m, deg in goals.items()]
        self.HWcontroller.setPosition(servos, duration=int(duration))
        for m in goals:
            m.torque_on = True

    class DXMotor:
        def __init__(self, controller, motor_id, model, offset, orientation, gear_ratio, name=None):
            self.name = name if name is not None else "m" + str(motor_id)
            self.id = motor_id
            self.model = model
            self.offset = offset
            self.orientation = 1 if orientation == "direct" else -1
            self.gear_ratio = gear_ratio
            self.controller = controller
            self.initial = 0.0
            # Last torque state we set, so set_position() only sends the
            # torque-enable packet when torque is actually off.
            self.torque_on = False
            self.current_limit = None   # XM/XE, read once

        def get_position(self):
            dxl_present_position, dxl_comm_result, dxl_error = self.controller.packet.read4ByteTxRx(
                self.controller.port,
                self.id,
                PRESENT_POSITION_ADD)
            if dxl_comm_result != COMM_SUCCESS:
                print("%s" % self.controller.packet.getTxRxResult(dxl_comm_result))
                return None
            elif dxl_error != 0:
                print("%s" % self.controller.packet.getRxPacketError(dxl_error))
                return None
            else:
                return self.ticks_to_deg(dxl_present_position)

        def ticks_to_deg(self, ticks):
            """Raw Present Position register -> joint degrees."""
            # Present Position is signed (negative in extended position mode).
            ticks = to_signed(ticks, 4)
            # Inverse of deg_to_ticks(): motor_deg = (GOAL * gear + offset) * orientation
            return (dxl_to_degree(ticks, self.model[0:2]) * self.orientation - self.offset) / self.gear_ratio

        def deg_to_ticks(self, goal):
            """Joint degrees -> Goal Position register value."""
            return degree_to_dxl((goal * self.gear_ratio + self.offset) * self.orientation, self.model[0:2])

        def read_status(self):
            """Torque, hardware error, load/current, voltage and temperature in one
            read (registers 64..146), or None if the motor does not answer.
            Same control table addresses on MX/ME (2.0) and XM/XE."""
            start, length = TORQUE_ENABLE_ADD, PRESENT_TEMPERATURE_ADD - TORQUE_ENABLE_ADD + 1
            data, dxl_comm_result, dxl_error = self.controller.packet.readTxRx(
                self.controller.port, self.id, start, length)
            if dxl_comm_result != COMM_SUCCESS or len(data) < length:
                return None

            def reg(addr, size):
                b = data[addr - start:addr - start + size]
                return to_signed(sum(v << (8 * i) for i, v in enumerate(b)), size)

            error = data[HARDWARE_ERROR_STATUS_ADD - start]
            if error:
                self.torque_on = False
            raw = reg(PRESENT_LOAD_ADD, 2)
            status = {
                'torque': bool(data[0]),
                'error': error,
                'voltage': reg(PRESENT_VOLTAGE_ADD, 2) / 10.0,
                'temperature': data[PRESENT_TEMPERATURE_ADD - start],
            }
            if self.model[0:2] in ('XM', 'XE'):
                # Present Current (2.69 mA/unit) as % of the motor's Current Limit,
                # so it reads like the MX Present Load
                if self.current_limit is None:
                    lim, res, _ = self.controller.packet.read2ByteTxRx(
                        self.controller.port, self.id, CURRENT_LIMIT_ADD)
                    self.current_limit = lim if res == COMM_SUCCESS and lim > 0 else 2047
                status['load_pct'] = round(100.0 * raw / self.current_limit, 1)
                status['current_ma'] = round(raw * 2.69)
            else:
                status['load_pct'] = raw / 10.0            # Present Load, 0.1 %/unit
            return status

        def hold(self):
            """Torque on where the motor is now (its old goal could be far away)."""
            deg = self.get_position()
            if deg is None:
                return False
            return bool(self.set_position(deg))

        def read_hardware_error(self):
            """Hardware Error Status register: 0 = OK, None = no answer.
            A motor with a hardware error has switched its own torque off and
            ignores goals until it is rebooted (or power-cycled)."""
            status, dxl_comm_result, dxl_error = self.controller.packet.read1ByteTxRx(
                self.controller.port, self.id, HARDWARE_ERROR_STATUS_ADD)
            if dxl_comm_result != COMM_SUCCESS:
                return None
            if status:
                self.torque_on = False
            return status

        def set_torque(self, torque):
            dxl_comm_result, dxl_error = self.controller.packet.write1ByteTxRx(self.controller.port, self.id,
                                                                               TORQUE_ENABLE_ADD,
                                                                               torque)
            if dxl_comm_result != COMM_SUCCESS:
                print("%s: %s" % (self.name, self.controller.packet.getTxRxResult(dxl_comm_result)))
                self.torque_on = False
            elif dxl_error != 0:
                print("%s (ID %d): %s" % (self.name, self.id, self.controller.packet.getRxPacketError(dxl_error)))
                self.torque_on = False
            else:
                self.torque_on = torque == TORQUE_ENABLE
                return 1

        def set_position(self, GOAL):
            # print("Motor %d pos: %d " % (self.id, (GOAL * self.gear_ratio + self.offset) * self.orientation))
            # print("motor %d cmd: %d " % (self.id, degree_to_dxl((GOAL * self.gear_ratio + self.offset) * self.orientation, self.model[0:2])))
            # Write the goal first, then enable torque (only if it is not
            # already on). Goal Position can be written with torque off, and
            # this order stops the motor from jumping to an old goal.
            dxl_comm_result, dxl_error = self.controller.packet.write4ByteTxRx(self.controller.port, self.id,
                                                                               GOAL_POSITION_ADD,
                                                                               self.deg_to_ticks(GOAL))
            if dxl_comm_result != COMM_SUCCESS:
                print("%s" % self.controller.packet.getTxRxResult(dxl_comm_result))
                # The motor may have rebooted or dropped torque: re-enable next time.
                self.torque_on = False
            elif dxl_error != 0:
                print("%s" % self.controller.packet.getRxPacketError(dxl_error))
                self.torque_on = False
            elif self.torque_on or self.set_torque(TORQUE_ENABLE):
                return 1
            return 0

        def get_load(self):
            dxl_present_load, dxl_comm_result, dxl_error = self.controller.packet.read2ByteTxRx(
                self.controller.port,
                self.id,
                PRESENT_LOAD_ADD)
            if dxl_comm_result != COMM_SUCCESS:
                print("%s" % self.controller.packet.getTxRxResult(dxl_comm_result))
                return None
            elif dxl_error != 0:
                print("%s" % self.controller.packet.getRxPacketError(dxl_error))
                return None
            else:
                return to_signed(dxl_present_load, 2) / 10

        def go_to_pos(self, pos, nbr_steps):
            steps = np.linspace(self.get_position(), pos, nbr_steps)
            for step in steps:
                self.set_position(step)
                time.sleep(0.01)

        def reset(self):
            self.go_to_pos(self.initial, 50)
            print("motor %d reseated" % self.id)

        def release(self):
            self.set_torque(TORQUE_DISABLE)

        def reboot(self):
            dxl_comm_result, dxl_error = self.controller.packet.reboot(self.controller.port, self.id)
            # A reboot always leaves torque off.
            self.torque_on = False
            if dxl_comm_result != COMM_SUCCESS:
                print("%s" % self.controller.packet.getTxRxResult(dxl_comm_result))
            elif dxl_error != 0:
                print("%s" % self.controller.packet.getRxPacketError(dxl_error))
            else:
                print("[ID:%03d] reboot Succeeded" % self.id)

    class HWMotor:
        def __init__(self, controller, motor_id, model, offset, orientation, gear_ratio, name=None):
            self.name = name if name is not None else "s" + str(motor_id)
            self.id = motor_id
            self.model = model
            self.offset = offset
            self.orientation = 1 if orientation == "direct" else -1
            self.gear_ratio = gear_ratio
            self.initial = 200
            self.controller = controller
            self.torque_on = False   # Hiwonder servos cannot report it: last command sent

        def get_position(self):
            """Joint degrees, or None if the servo did not answer."""
            raw = hw_read_position(self.controller, self.id)
            if raw is None:
                return None
            # Inverse of set_position(): servo_deg = (GOAL * gear + offset) * orientation
            return (dxl_to_degree(raw, self.model[0:5]) * self.orientation - self.offset) / self.gear_ratio

        def goal_to_servo(self, GOAL):
            """Joint degrees -> servo position 0..1000."""
            return degree_to_dxl((GOAL * self.gear_ratio + self.offset) * self.orientation, self.model[0:5])

        def set_position(self, GOAL, duration=10):
            self.controller.setPosition(self.id, self.goal_to_servo(GOAL), duration)
            self.torque_on = True

        def hold(self):
            """Torque on where the servo is now."""
            deg = self.get_position()
            if deg is None:
                return False
            self.set_position(deg, duration=100)
            return True

        def release(self):
            self.controller.servoOff(self.id)
            self.torque_on = False






if __name__ == "__main__":
    myRobot = Robot("config.json")
    print("DONE")
