import math
import time

from ikpy.chain import Chain
from ikpy.link import OriginLink, URDFLink
import constants

from motors import Motor


class Leg:
    """
    Defines a Leg, consisting of a `hip` Motor and a `knee` Motor.
    """
    def __init__(self, hip: Motor, knee: Motor):
        self.hip = hip
        self.knee = knee

        # where the foot was last sent, inches
        self.foot_x = None
        self.foot_y = None

        self.leg_chain = Chain.from_urdf_file("./leg2Motor.urdf")

        
    def estop(self):
        """
        Disables all motors in this Leg.
        """
        self.hip.disable()
        self.knee.disable()

    # accepts degrees, returns (bx, by, ax, ay) in inches
    def forward(self, theta1: float, theta2: float) -> tuple[float, float, float, float]:
        """
        Returns the x, y position each motor the leg based on the motor angles.
        Args:
            theta1: the angle of the hip motor
            theta2: the angle of the knee motor
        Returns:
            four floats; x and y coordinates of the knee (b) and the foot (a)
        """
        # TODO: Make this use ikpy

        theta1 = math.radians(theta1)
        theta2 = math.radians(theta2)

        bx = -constants.TOP_LINK * math.sin(theta1)
        by = constants.PIVOT_Y - constants.TOP_LINK * math.cos(theta1)
        ax = bx + constants.BOTTOM_LINK * math.sin(theta2)
        ay = by - constants.BOTTOM_LINK * math.cos(theta2)
        return bx, by, ax, ay

    # accepts (ty, tz) in inches, returns (theta1, theta2) in degrees
    def inverse(self, ty: float, tz: float):
        """
        Returns the angle each motor should be at to move the leg to the given (y,z) position.
        """

        d = math.sqrt(ty**2 + (constants.PIVOT_Y - tz)**2)
        if d < constants.MIN_REACH or d > constants.MAX_REACH:
            print("can't go there")
            return None

        ik_result = self.leg_chain.inverse_kinematics([0,ty,tz])
        return ik_result[0], ik_result[1]
        # beta = math.acos((constants.TOP_LINK**2 - constants.BOTTOM_LINK**2 + d**2) / (2 * constants.TOP_LINK * d))
        # alpha = math.atan2(-tx, constants.PIVOT_Y - ty)

        # best = None
        # for side in [1, -1]:
        #     theta1 = alpha + side * beta
        #     bx = -constants.TOP_LINK * math.sin(theta1)
        #     by = constants.PIVOT_Y - constants.TOP_LINK * math.cos(theta1)
        #     theta2 = math.atan2(tx - bx, by - ty)
        #     theta1 = math.degrees(theta1)
        #     theta2 = math.degrees(theta2)

        #     # no motors attached, nothing to check against
        #     if self.hip is None:
        #         return theta1, theta2

        #     # the knee motor turns by the bend, theta1 + theta2
        #     theta1 = self.hip.fit_in_range(theta1)
        #     if theta1 is None:
        #         continue
        #     bend = self.knee.fit_in_range(theta1 + theta2)
        #     if bend is None:
        #         continue
        #     theta2 = bend - theta1

        #     change = abs(theta1 - self.hip.ik_angle) + abs(bend - self.knee.ik_angle)
        #     if best is None or change < best[0]:
        #         best = (change, theta1, theta2)

        # if best is None:
        #     print("can't go there")
        #     return None
        # return best[1], best[2]

    def calibrate(self):
        """
        Runs :func:`Motor.calibrate` on each motor, then runs :func:`forward` to write the leg's position to :attr:`foot_x` and :attr:`foot_y`.
        """
        self.hip.calibrate()
        self.knee.calibrate()

        theta1, theta2 = self.get_angles()
        bx, by, self.foot_x, self.foot_y = self.forward(theta1, theta2)

    def enable(self):
        """Runs :func:`Motor.enable` on each motor."""
        self.hip.enable()
        self.knee.enable()

    def disable(self):
        """Runs :func:`Motor.disable` on each motor."""
        self.hip.disable()
        self.knee.disable()

    def get_angles(self):
        """Returns the angle of each motor based on each motor's :attr:`Motor.ik_angle`"""
        theta1 = self.hip.get_ik_angle()
        knee = self.knee.get_ik_angle()
        return theta1, knee - theta1

    def foot_force_to_torque(self, theta1: float, theta2: float, fx: float, fy: float):
        """
        accepts degrees and the push the foot makes on the ground in newtons,
        returns (hip, knee) motor torques in Nm, knee motor turns by the bend so it's theta1 + theta2

        #TODO: Write a good docstring that actually explains what this does
        """
        theta1 = math.radians(theta1)
        theta2 = math.radians(theta2)

        constants.TOP_LINK_m = constants.TOP_LINK * 0.0254 # to meters from inches
        constants.BOTTOM_LINK_m = constants.BOTTOM_LINK * 0.0254

        hip_torque = fx * (-constants.TOP_LINK_m * math.cos(theta1) - constants.BOTTOM_LINK_m * math.cos(theta2)) + fy * (constants.TOP_LINK_m * math.sin(theta1) - constants.BOTTOM_LINK_m * math.sin(theta2))
        knee_torque = fx * constants.BOTTOM_LINK_m * math.cos(theta2) + fy * constants.BOTTOM_LINK_m * math.sin(theta2)
        return hip_torque, knee_torque

    def move_to(self, tx: float, ty: float) -> tuple[float, float]:
        """
        Uses inverse kinematics to move the leg to a given (x,y) position (aka (y,z))
        Args:
            tx: the x coordinate; forward and backwards
            ty: the y coordinate; up and down
        Returns:
            the inverse kinematics angle of the hip and the knee
        """
        angles = self.inverse(tx, ty)
        if angles is None:
            return None
        theta1, theta2 = angles

        self.hip.move_to_ik_angle(theta1)
        self.knee.move_to_ik_angle(theta1 + theta2)
        self.foot_x = tx
        self.foot_y = ty
        return theta1, theta2

    def smooth_move_to(self, tx: float, ty: float, speed:float=5):
        """
        Smoothly moves the leg to a given position over a given time in seconds (TODO: Check if its actually seconds)
        Args:
            tx: the x coordinate; forward and backwards
            ty: the y coordinate; up and down
            speed: the time it takes to move to the given position
        Returns:
            tx and ty
        """
        start_x = self.foot_x
        start_y = self.foot_y

        distance = math.sqrt((tx - start_x)**2 + (ty - start_y)**2)
        steps = max(1, int(distance / speed / constants.STEP_TIME))

        next_tick = time.time()
        for i in range(1, steps + 1):
            s = 3 * (i / steps)**2 - 2 * (i / steps)**3
            x = start_x + (tx - start_x) * s
            y = start_y + (ty - start_y) * s
            if self.move_to(x, y) is None:
                return None

            next_tick = next_tick + constants.STEP_TIME
            time.sleep(max(0, next_tick - time.time()))

        return tx, ty