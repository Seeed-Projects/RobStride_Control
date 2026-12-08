import math
import struct
import time

from robstride_dynamics import RobstrideBus, ParameterType, CommunicationType
from robstride_dynamics import Motor as BusMotor
import constants


class Motor:
    """Defines a single motor on a given :class:`RobstrideBus`"""
    def __init__(self, bus: RobstrideBus, name:str, can_id:int, boot_encoder, boot_ik_angle, direction, min_ik_angle, max_ik_angle, model:str="rs-01"):
        self.bus = bus
        self.name = name
        self.can_id = can_id
        self.model = model
        self.boot_encoder = boot_encoder
        self.boot_ik_angle = boot_ik_angle
        self.direction = direction
        self.min_ik_angle = min_ik_angle
        self.max_ik_angle = max_ik_angle
        self.safe_min_ik_angle = min_ik_angle + constants.SAFETY_MARGIN
        self.safe_max_ik_angle = max_ik_angle - constants.SAFETY_MARGIN

        # last known IK angle of this joint
        self.ik_angle = None

        # every command sent and what the motor answered, main.py writes it to a file
        self.log = []
        # label for the log rows, main.py sets it ("crouch", "push", ...)
        self.phase = ""
        # also log current and supply voltage, each one is an extra trip on the bus so main.py turns it off for the push
        self.log_current = True

        bus.motors[name] = BusMotor(can_id, model)

    def encoder_to_ik_angle(self, encoder):
        turned = encoder - self.boot_encoder
        return self.boot_ik_angle + self.direction * turned

    def ik_angle_to_encoder(self, ik_angle):
        turned = ik_angle - self.boot_ik_angle
        return self.boot_encoder + self.direction * turned

    def fit_in_range(self, ik_angle):
        for turn in (0, 360, -360):
            if self.min_ik_angle - constants.SAFETY_MARGIN <= ik_angle + turn <= self.max_ik_angle + constants.SAFETY_MARGIN:
                return ik_angle + turn
        return None

    def read_encoder(self):
        return math.degrees(self.bus.read(self.name, ParameterType.MECHANICAL_POSITION))

    def calibrate(self):
        """Reads the motor's encoder and saves its :attr:`ik_angle`"""
        encoder = self.read_encoder()
        self.ik_angle = self.encoder_to_ik_angle(encoder)

    def enable(self):
        self.bus.write(self.name, ParameterType.MODE, 0)
        self.bus.write(self.name, ParameterType.TORQUE_LIMIT, constants.TORQUE_LIMIT)
        self.bus.write(self.name, ParameterType.CURRENT_KP, constants.CURRENT_KP)
        self.bus.write(self.name, ParameterType.CURRENT_FILTER_GAIN, constants.CURRENT_FILTER_GAIN)
        self.bus.enable(self.name)
        # hold where it is right now, so it doesn't jump to an old target the moment it turns on
        self.ik_angle = self.get_ik_angle()
        self.move_to_ik_angle(self.ik_angle)

    def disable(self):
        self.bus.disable(self.name)

    def get_ik_angle(self):
        self.ik_angle = self.encoder_to_ik_angle(self.read_encoder())
        return self.ik_angle

    # MIT mode: spring toward the target with kp, kd, plus torque in Nm, returns where the joint is right now
    def move_to_ik_angle(self, target_ik_angle: float, kp:float=constants.MIT_KP, kd:float=constants.MIT_KD, torque:float=0):
        """
        Uses MIT mode to move the motor to an angle in the inverse kinematics space. 
        """
        # clamp to the safe range, but if the joint is already past it (knee on its hard stop at boot)
        # let it stay where it is instead of snapping inside all at once
        low = min(self.safe_min_ik_angle, self.ik_angle)
        high = max(self.safe_max_ik_angle, self.ik_angle)
        target_ik_angle = min(max(target_ik_angle, low), high)
        encoder = self.ik_angle_to_encoder(target_ik_angle)

        self.bus.write_operation_frame(self.name, math.radians(encoder), kp, kd, 0, torque * self.direction)
        position, velocity, measured_torque, temperature = self.bus.read_operation_frame(self.name)

        self.ik_angle = self.encoder_to_ik_angle(math.degrees(position))

        current = 0
        volts = 0
        if self.log_current:
            current = self.bus.read(self.name, ParameterType.IQ_FILTERED) * self.direction
            volts = self.bus.read(self.name, ParameterType.VBUS)

        # time, phase, what was asked, then what the motor says: IK angle, IK deg/s, torque in IK direction,
        # current in amps (0 when not read), supply volts (0 when not read)
        self.log.append((time.time(), self.phase, target_ik_angle, kp, kd, torque,
                         self.ik_angle, math.degrees(velocity) * self.direction, measured_torque * self.direction, current, volts))
        return self.ik_angle

    # CSP position mode, not used
    # def enable_csp(self):
    #     # target = where it is right now, so it doesn't jump to an old target the moment it turns on
    #     here = math.radians(self.read_encoder())
    #     self.bus.write(self.name, ParameterType.MODE, 5)
    #     self.bus.write(self.name, ParameterType.POSITION_TARGET, here)
    #     self.bus.enable(self.name)
    #     self.bus.write(self.name, ParameterType.VELOCITY_LIMIT, math.radians(CSP_SPEED_LIMIT))
    #     self.bus.write(self.name, ParameterType.POSITION_TARGET, here)
    #
    # def csp_move_to_ik_angle(self, target_ik_angle):
    #     low = min(self.safe_min_ik_angle, self.ik_angle)
    #     high = max(self.safe_max_ik_angle, self.ik_angle)
    #     target_ik_angle = min(max(target_ik_angle, low), high)
    #     encoder = self.ik_angle_to_encoder(target_ik_angle)
    #
    #     # same as bus.write, but keeps the motor's reply instead of throwing it away
    #     data = struct.pack("<HHf", ParameterType.POSITION_TARGET[0], 0, math.radians(encoder))
    #     self.bus.transmit(CommunicationType.WRITE_PARAMETER, self.bus.host_id, self.can_id, data)
    #     position, velocity, torque, temperature = self.bus.receive_status_frame(self.name)
    #
    #     self.ik_angle = self.encoder_to_ik_angle(math.degrees(position))
    #     return self.ik_angle
