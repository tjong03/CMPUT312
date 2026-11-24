
import numpy as np


class RobotKinematics:

    def __init__(self, L1, L2, gear_ratios=None):

        self.L1 = L1
        self.L2 = L2

        # Motor revolutions per joint revolution
        self.gear_ratios = gear_ratios if gear_ratios is not None else [1, 1, 1]

    # Inverse kinematics
    def inverse_kinematics(self, x, y, z):

        L1 = self.L1
        L2 = self.L2

        r = np.sqrt(x**2 + y**2)

        # Joint 3
        theta3 = np.arctan2(y, x)

        # Cosine rule
        D = (r**2 + z**2 - L1**2 - L2**2) / (2 * L1 * L2)

        if abs(D) > 1:
            raise ValueError("Target position is outside robot workspace")

        # Joint 2
        theta2 = np.arccos(D)

        # Joint 1
        theta1 = (
            np.arctan2(z, r)
            - np.arctan2(
                L2 * np.sin(theta2),
                L1 + L2 * np.cos(theta2)
            )
        )

        return np.array([theta1, theta2, theta3])

    # Convert joint angles into motor revolutions
    def angles_to_revolutions(self, angles):

        angles = np.array(angles)

        revolutions = angles / (2 * np.pi)

        return revolutions * np.array(self.gear_ratios)

    # Calculate Jacobian
    def jacobian(self, theta1, theta2, theta3):

        L1 = self.L1
        L2 = self.L2

        r = L1 * np.cos(theta1) + L2 * np.cos(theta1 + theta2)

        r1 = L1 * np.sin(theta1) + L2 * np.sin(theta1 + theta2)
        r2 = L2 * np.sin(theta1 + theta2)

        s1 = L1 * np.cos(theta1) + L2 * np.cos(theta1 + theta2)
        s2 = L2 * np.cos(theta1 + theta2)

        J = np.array([
            [-r1 * np.cos(theta3), -r2 * np.cos(theta3), -r * np.sin(theta3)],
            [-r1 * np.sin(theta3), -r2 * np.sin(theta3),  r * np.cos(theta3)],
            [s1,                    s2,                    0]
        ])

        return J

    # Convert Cartesian force vector into joint torques
    def force_to_torque(self, angles, force):

        J = self.jacobian(*angles)

        force = np.array(force)

        return J.T @ force

    # Main interface
    def calculate(self, x, y, z, force):

        angles = self.inverse_kinematics(x, y, z)

        revolutions = self.angles_to_revolutions(angles)

        torque = self.force_to_torque(angles, force)

        return {
            "angles": angles,
            "revolutions": revolutions,
            "torques": torque
        }


if __name__ == "__main__":

    robot = RobotKinematics(
        L1=0.3,
        L2=0.2,
        gear_ratios=[1, 1, 1]
    )

    # Desired Cartesian position
    x = 0.2
    y = 0.1
    z = 0.3

    # Cartesian force vector (Newtons)
    force = [0, 0, 1]

    result = robot.calculate(x, y, z, force)

    print("Joint angles (rad):")
    print(result["angles"])

    print("\nMotor revolutions:")
    print(result["revolutions"])

    print("\nJoint torques (Nm):")
    print(result["torques"])
