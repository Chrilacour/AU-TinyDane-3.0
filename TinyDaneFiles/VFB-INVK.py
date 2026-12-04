import math
import time
from adafruit_servokit import ServoKit

kit = ServoKit(channels=16, address=0x40)
kit.servo[0].actuation_range = 120
kit.servo[1].actuation_range = 120
kit.servo[2].actuation_range = 120

# Servo channels: 0 = thigh (TA), 1 = knee (KA), 2 = hip
THIGH_CH, KNEE_CH, HIP_CH = 0, 1, 2

# Servo angle [deg] at the 0-position. Determine experimentally.
OFFSET_1 = 40   # thigh servo
OFFSET_2 = 66  # knee servo
OFFSET_3 = 59    # hip servo

# Joint angles (from the IK equations) at the pose where the offsets were
# measured: leg straight and hanging vertically down.
# x is horizontal, so a vertical thigh is theta0 = 90, a straight knee is theta1 = 0.
THETA0_REF = 90
THETA1_REF = 0

# Leg dimensions [mm]
L1 = 79
L2 = 85
L_OH = 24


def clamp(angle, lo=0, hi=120):
    """Limit a servo command to the actuation range."""
    limited = max(lo, min(hi, angle))
    if limited != angle:
        print(f"  warning: {angle:.2f} clamped to {limited}")
    return limited


def inverse_kinematics(x, y, z):
    """Return joint angles (theta0 thigh, theta1 knee, theta2 hip) in degrees."""
    L_htg = math.sqrt((z+L_OH)**2 + y**2 + x**2)
    L_ltg = math.sqrt(L_htg**2 - L_OH**2)

    alpha = math.degrees(math.acos((L1**2 + L_ltg**2 - L2**2) / (2 * L1 * L_ltg)))
    beta = math.degrees(math.acos((L2**2 + L1**2 - L_ltg**2) / (2 * L2 * L1)))
    gamma = math.degrees(math.acos(x / L_ltg))

    theta0 = gamma + alpha                      # thigh angle
    theta1 = 180 - beta                         # knee angle
    theta2 = math.degrees(math.atan(z / y))     # CHANGE in hip angle
    return theta0, theta1, theta2


def joints_to_servos(theta0, theta1, theta2):
    """Convert joint angles to servo commands (degrees).

    Forward relations (from the 0-position):
        d_theta0 = dTA
        d_theta1 = (35/39) * (dKA + dTA)
    Inverted:
        dTA = d_theta0
        dKA = (39/35) * d_theta1 - dTA
    """
    d_theta0 = theta0 - THETA0_REF
    d_theta1 = theta1 - THETA1_REF

    dTA = d_theta0
    dKA = (39 / 35) * d_theta1 - dTA

    TA = OFFSET_1 + dTA
    KA = OFFSET_2 + dKA
    HA = OFFSET_3 + theta2
    return TA, KA, HA


def move_to(x, y, z):
    theta0, theta1, theta2 = inverse_kinematics(x, y, z)
    TA, KA, HA = joints_to_servos(theta0, theta1, theta2)
    print(f"theta0={theta0:.2f}  theta1={theta1:.2f}  theta2={theta2:.2f}")
    print(f"TA={TA:.2f}  KA={KA:.2f}  HA={HA:.2f}")
    kit.servo[THIGH_CH].angle = clamp(TA)
    kit.servo[KNEE_CH].angle = clamp(KA)
    kit.servo[HIP_CH].angle = clamp(HA)


if __name__ == "__main__":
    while True:
        try:
            x, y, z = map(float, input("x y z [mm]: ").split())
        except ValueError:
            break
        move_to(x, y, z)
        time.sleep(0.5)