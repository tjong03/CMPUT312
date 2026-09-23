#!/usr/bin/env python3

import csv
import math
import time
from ev3dev2.motor import MoveTank, OUTPUT_A, OUTPUT_B
from ev3dev2.sensor import INPUT_3
from ev3dev2.sensor.lego import GyroSensor

commands = [[80, 60, 2], [60, 60, 1], [-50, 80, 2]]  # Fixed: row3 duration is 2s
tank_drive = MoveTank(OUTPUT_A, OUTPUT_B)

# Robot parameters
wheel_radius = 0.056 / 2  # meters (28 mm radius = 56 mm diameter)
wheel_separation = 0.138  # meters (distance between wheel centers)
left_motor = tank_drive.left_motor
right_motor = tank_drive.right_motor

gyro = GyroSensor(INPUT_3)

def main():
    # Pose state
    x_position = 0.0
    y_position = 0.0
    theta = 0.0

    # Reset sensors
    gyro.reset()
    left_motor.reset()  # Reset encoders to zero
    right_motor.reset()

    # Initial encoder positions (now at zero)
    prev_right = 0
    prev_left = 0

    dt = 0.02  # 50 Hz sampling rate
    trajectory_data = []  # Store trajectory for analysis

    for command_idx, command in enumerate(commands):
        left_speed = command[0]
        right_speed = command[1]
        duration = command[2]

        tank_drive.on(left_speed, right_speed)
        
        start_time = time.time()
        command_start = True
        
        while time.time() - start_time < duration:
            loop_start = time.time()

            new_right = right_motor.position
            new_left = left_motor.position

            # Encoder positions are in degrees; convert to arc length in meters
            right_traveled = math.radians(new_right - prev_right) * wheel_radius
            left_traveled = math.radians(new_left - prev_left) * wheel_radius

            prev_right = new_right
            prev_left = new_left

            # Differential drive kinematics
            delta_theta = (right_traveled - left_traveled) / wheel_separation
            distance = (right_traveled + left_traveled) / 2.0

            # Arc approximation: exact kinematics for small timesteps
            if abs(delta_theta) > 1e-6:
                # Exact arc kinematics: R = distance / delta_theta
                arc_factor = math.sin(delta_theta) / delta_theta
                # Midpoint orientation (before rotation completes)
                mid_theta = theta + (delta_theta / 2.0)
            else:
                # Straight line approximation
                arc_factor = 1.0
                mid_theta = theta

            # Update position in world frame
            x_position += distance * arc_factor * math.cos(mid_theta)
            y_position += distance * arc_factor * math.sin(mid_theta)
            
            # Update orientation
            theta += delta_theta
            theta = math.atan2(math.sin(theta), math.cos(theta))  # Wrap to (-π, π]

            # Record trajectory point
            trajectory_data.append({
                'time': time.time() - start_time,
                'command_row': command_idx,
                'x': x_position,
                'y': y_position,
                'theta': theta,
                'gyro_angle': gyro.angle,
                'left_motor_pos': new_left,
                'right_motor_pos': new_right,
                'left_speed_cmd': left_speed,
                'right_speed_cmd': right_speed
            })

            # Maintain constant loop period
            elapsed = time.time() - loop_start
            if elapsed < dt:
                time.sleep(dt - elapsed)

    tank_drive.stop()

    # Write full trajectory to CSV for plotting
    with open("trajectory_data.csv", "w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=trajectory_data[0].keys())
        writer.writeheader()
        writer.writerows(trajectory_data)

    # Write final pose summary
    with open("final_pose.csv", "w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["Metric", "Value"])
        writer.writerow(["Final X (m)", x_position])
        writer.writerow(["Final Y (m)", y_position])
        writer.writerow(["Final Theta (rad)", theta])
        writer.writerow(["Final Theta (deg)", math.degrees(theta)])
        writer.writerow(["Gyro Final Angle (deg)", gyro.angle])

if __name__ == "__main__":
    main()