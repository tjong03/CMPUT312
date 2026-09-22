#!/usr/bin/env python3

import csv
import math
import time
from ev3dev2.motor import MoveTank, OUTPUT_A, OUTPUT_B
from ev3dev2.sensor import INPUT_3
from ev3dev2.sensor.lego import GyroSensor

commands = [[80, 60, 2], [60, 60, 1], [-50, 80, 1]]
tank_drive = MoveTank(OUTPUT_A, OUTPUT_B)

wheel_radius = 0.056 / 2
wheel_seperation = 0.138
left_motor = tank_drive.left_motor
right_motor = tank_drive.right_motor

gyro = GyroSensor(INPUT_3)

def main():
    x_position = 0.0
    y_position = 0.0
    theta = 0.0

    gyro.reset()
    
    prev_right = right_motor.position
    prev_left = left_motor.position

    dt = 0.02  # 50 Hz sampling rate for accurate integration

    for command in commands:
        left_speed = command[0]
        right_speed = command[1]
        duration = command[2]

        # Start motors non-blocking
        tank_drive.on(left_speed, right_speed)
        
        start_time = time.time()
        while time.time() - start_time < duration:
            loop_start = time.time()

            new_right = right_motor.position
            new_left = left_motor.position

            # Distance traveled by each wheel in meters
            right_traveled = math.radians(new_right - prev_right) * wheel_radius
            left_traveled = math.radians(new_left - prev_left) * wheel_radius

            # Update previous encoder positions immediately
            prev_right = new_right
            prev_left = new_left

            # Kinematic updates
            delta_theta = (right_traveled - left_traveled) / wheel_seperation
            distance = (right_traveled + left_traveled) / 2.0

            # Exact Arc Kinematics Equation
            if abs(delta_theta) > 1e-6:
                arc_factor = math.sin(delta_theta) / delta_theta
            else:
                arc_factor = 1.0

            mid_theta = theta + (delta_theta / 2.0)
            x_position += distance * arc_factor * math.cos(mid_theta)
            y_position += distance * arc_factor * math.sin(mid_theta)
            theta += delta_theta

            # Wrap theta to (-pi, pi]
            theta = math.atan2(math.sin(theta), math.cos(theta))

            # Maintain constant loop period dt
            elapsed = time.time() - loop_start
            if elapsed < dt:
                time.sleep(dt - elapsed)

    tank_drive.stop()

    with open("motor_data.csv", "w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["x_position", "y_position", "theta", "gyro_theta"])
        writer.writerow([x_position, y_position, theta, gyro.angle])

if __name__ == "__main__":
    main()