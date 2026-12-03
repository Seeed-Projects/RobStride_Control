from typing import final

# - main.py
# foot (x, y) in inches, (0, 0) is the neutral foot spot, hip is at (0, 8.586)
SPEED = 3   # foot speed, inches per second

# hop, foot heights in inches, straight leg is -3.55
STAND_Y = -1          # standing on the ground
CROUCH_Y = 5          # crouch before the push, a bent knee moves the foot fastest so the push lives up here
PUSH_UNTIL_Y = 0      # stop pushing here, below this the knee spins fast but the foot barely speeds up
LAND_Y = -2.0         # close to where the push ends, so it doesn't yank the leg back mid air
LAND_KP = 15          # soft spring for landing, gives on touchdown instead of slamming
LAND_KD = 1.5         # damping for landing, soaks up the touchdown
HOP_FORCE = 60        # newtons, foot pushing the ground down, 10 Nm limit caps it near 68 from this crouch
PUSH_TIME_MAX = 0.3   # seconds, gives up pushing after this
PUSH_KP = 40          # how hard the hip keeps the foot straight under itself during the push, knee gets 0




# - ik.py
# convention
# x = sideways, y = forward and back, z = up/down, all in inches
# theta0 = tilt, theta1 = hip, theta2 = knee, all in degrees
# neutral: theta0 = 0, theta1 and theta2 about 45, foot at (0, 0, 0)

# slightly silly cordinate system
PIVOT_Y = 8.586
TOP_LINK = 6.142
BOTTOM_LINK = 6.0
HIP_OFFSET = 2.895

# deadzones
MIN_REACH = 2.3
MAX_REACH = TOP_LINK + BOTTOM_LINK
TILT_MIN = -20
TILT_MAX = 90

# seconds between commands sent to the motors, 0.01 = 100 per second
STEP_TIME = 0.01

# - motors.py

# all degrees
BAND = 360 / 7.75
SAFETY_MARGIN = 5

# Nm
TORQUE_LIMIT = 10

# MIT gains, motor units: kp in Nm/rad, kd in Nm per rad/s
MIT_KP = 40
MIT_KD = 1.5

CURRENT_KP = 0.125
CURRENT_FILTER_GAIN = 0.1

# position mode (CSP) top speed, degrees/s
# CSP_SPEED_LIMIT = 360

KNEE_CAN_ID = 1
KNEE_BOOT_ENCODER = -12.56    # after tensioning the belt more
KNEE_BOOT_IK_ANGLE = 154.55
KNEE_DIRECTION = -1
KNEE_MIN_IK_ANGLE = -135.45   
# hard stop is at 154.55, this puts the safe max 2 past it so it can press into the stop
KNEE_MAX_IK_ANGLE = 154.55 + SAFETY_MARGIN + 2

HIP_CAN_ID = 2
HIP_BOOT_ENCODER = -20.654
HIP_BOOT_IK_ANGLE = 0
HIP_DIRECTION = 1
HIP_MIN_IK_ANGLE = -97
HIP_MAX_IK_ANGLE = 178