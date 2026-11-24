import asyncio
import numpy as np
import moteus


class RobotKinematics:

    def __init__(self, L1, L2, gear_ratios=None, directions=None):
        self.L1 = L1
        self.L2 = L2
        self.gear_ratios = gear_ratios or [1, 1, 1]
        # +1 if positive motor rotation matches positive IK angle (CCW), else -1.
        # Order matches the angles: [shoulder (theta1), elbow (theta2), base (theta3)]
        self.directions = directions or [1, 1, 1]
        self.last_theta3 = 0.0

    def inverse_kinematics(self, x, y, z):
        L1 = self.L1
        L2 = self.L2

        # Base rotation
        r = np.sqrt(x**2 + y**2)

        if r > 1e-8:
            theta3 = np.arctan2(y, x)
            self.last_theta3 = theta3
        else:
            theta3 = self.last_theta3

        # Shoulder and elbow calculations
        D = (r**2 + z**2 - L1**2 - L2**2) / (2 * L1 * L2)

        if abs(D) > 1.0:
            raise ValueError("Target position outside robot workspace")

        D = np.clip(D, -1.0, 1.0)

        theta2 = np.arccos(D)

        theta1 = (
            np.arctan2(z, r)
            - np.arctan2(
                L2 * np.sin(theta2),
                L1 + L2 * np.cos(theta2)
            )
        )

        return np.array([theta1, theta2, theta3])

    def angles_to_revolutions(self, angles):
        return (angles / (2 * np.pi)
                * np.array(self.gear_ratios)
                * np.array(self.directions))

    @property
    def reach(self):
        """Maximum horizontal reach in metres (arm fully extended)."""
        return self.L1 + self.L2

    def tip_speed_to_motor_rev(self, value, gear_index):
        """Convert a tip speed (m/s) or acceleration (m/s^2) at full reach
        into motor revolutions per second (or per second^2)."""
        return value / (2 * np.pi * self.reach) * self.gear_ratios[gear_index]

    def motor_rev_to_tip_distance(self, revs, gear_index):
        """Convert motor revolutions into arc length in metres at full reach."""
        return (revs / self.gear_ratios[gear_index]
                * self.directions[gear_index] * 2 * np.pi * self.reach)

    def calculate(self, x, y, z):
        angles = self.inverse_kinematics(x, y, z)
        joint_revolutions = self.angles_to_revolutions(angles)

        # Return shoulder, elbow and base positions (revolutions)
        return [
            joint_revolutions[0],   # shoulder (theta1)
            joint_revolutions[1],   # elbow    (theta2)
            joint_revolutions[2],   # base     (theta3)
        ]


# Robot dimensions (metres)
robot = RobotKinematics(
    L1=0.200,
    L2=0.180,
    gear_ratios=[1, 1, 1],
    # Viewed from the side (x right, z up), IK angles are positive CCW.
    # Motor 2 (shoulder): positive = CCW -> +1
    # Motor 3 (elbow):    positive = CW  -> -1
    # Motor 1 (base):     positive = CCW viewed from above -> +1 (flip if it turns the wrong way)
    directions=[1, -1, 1]
)

# Tuning (all distances in metres, measured at the tip at full reach)
TIP_SPEED_LIMIT = 0.10    # m/s
TIP_ACCEL_LIMIT = 0.10    # m/s^2
ARM_MAX_TORQUE = 0.5      # N*m (torque cannot be expressed in metres)
BASE_MAX_TORQUE = 1.0     # N*m, higher so the base resists reaction torque
BASE_KP_SCALE = 2.0       # stiffer hold for the base
BASE_KD_SCALE = 2.0

# Motor index -> gear_ratios index (base uses theta3, shoulder theta1, elbow theta2)
BASE_G, SHOULDER_G, ELBOW_G = 2, 0, 1


async def main():

    transport = moteus.get_singleton_transport()

    motors = [
        moteus.Controller(id=1, transport=transport),
        moteus.Controller(id=2, transport=transport),
        moteus.Controller(id=3, transport=transport)
    ]

    print("Connected to moteus controllers")

    # Desired Cartesian coordinates (metres)
    x = -0.2
    y = 0.25
    z = -0.2

    try:

        # Clear any faults and make sure nothing is moving before reading
        await asyncio.gather(*[m.set_stop() for m in motors])
        await asyncio.sleep(0.2)

        # Read current base position
        base_result = await motors[0].query()
        base_position = base_result.values[moteus.Register.POSITION]

        print("Current base position: %.4f m (arc at full reach)"
              % robot.motor_rev_to_tip_distance(base_position, BASE_G))

        # Convert metric limits to per-motor rev/s and rev/s^2
        v_base = robot.tip_speed_to_motor_rev(TIP_SPEED_LIMIT, BASE_G)
        a_base = robot.tip_speed_to_motor_rev(TIP_ACCEL_LIMIT, BASE_G)
        v_sh = robot.tip_speed_to_motor_rev(TIP_SPEED_LIMIT, SHOULDER_G)
        a_sh = robot.tip_speed_to_motor_rev(TIP_ACCEL_LIMIT, SHOULDER_G)
        v_el = robot.tip_speed_to_motor_rev(TIP_SPEED_LIMIT, ELBOW_G)
        a_el = robot.tip_speed_to_motor_rev(TIP_ACCEL_LIMIT, ELBOW_G)

        # Calculate shoulder and elbow positions
        shoulder, elbow, base_target = robot.calculate(x, y, z)

        print("\nTarget XYZ:", x, y, z)
        print("\nMotor targets (arc length at full reach, metres):")
        print("Motor 1 (Base):     %.4f m" % robot.motor_rev_to_tip_distance(base_target, BASE_G))
        print("Motor 2 (Shoulder): %.4f m" % robot.motor_rev_to_tip_distance(shoulder, SHOULDER_G))
        print("Motor 3 (Elbow):    %.4f m" % robot.motor_rev_to_tip_distance(elbow, ELBOW_G))

        # Continuously send position commands
        while True:

            await asyncio.gather(

                # Motor 1: Base rotation toward the target
                motors[0].set_position(
                    position=float(base_target),
                    velocity=0.0,
                    velocity_limit=v_base,
                    accel_limit=a_base,
                    maximum_torque=BASE_MAX_TORQUE,
                    kp_scale=BASE_KP_SCALE,
                    kd_scale=BASE_KD_SCALE,
                ),

                # Motor 2: Shoulder
                motors[1].set_position(
                    position=float(shoulder),
                    velocity=0.0,
                    velocity_limit=v_sh,
                    accel_limit=a_sh,
                    maximum_torque=ARM_MAX_TORQUE,
                ),

                # Motor 3: Elbow
                motors[2].set_position(
                    position=float(elbow),
                    velocity=0.0,
                    velocity_limit=v_el,
                    accel_limit=a_el,
                    maximum_torque=ARM_MAX_TORQUE,
                ),
            )

            await asyncio.sleep(0.02)

    except ValueError as e:
        print("Kinematics error:", e)

    finally:
        await asyncio.gather(*[motor.set_stop() for motor in motors])


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nStopped")