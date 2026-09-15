#!/usr/bin/env python3

from time import sleep

from ev3dev2.motor import LargeMotor, OUTPUT_A, OUTPUT_B, SpeedPercent, MoveTank
from ev3dev2.sensor import INPUT_1
from ev3dev2.sensor.lego import TouchSensor
from ev3dev2.led import Leds
import csv
import time

tank_drive = MoveTank(OUTPUT_A, OUTPUT_B)


# Get individual motors
left_motor = tank_drive.left_motor
right_motor = tank_drive.right_motor

# Reset encoder positions
left_motor.position = 0
right_motor.position = 0

with open("motor_data.csv", "w", newline="") as file:
    writer = csv.writer(file)

    # Header
    writer.writerow([
        "time",
        "position_degrees_L",
        "position_degrees_R",
        "rotations_L",
        "rotations_R",
        "RPS_L",
        "RPS_R"
    ])

    # Start motors
    tank_drive.on(SpeedPercent(50), SpeedPercent(50))

    start_time = time.time()

    previous_left = left_motor.position
    previous_right = right_motor.position
    previous_time = start_time

    try:
        while time.time() - start_time < 3:

            # Current values
            current_time = time.time()
            position_left = left_motor.position
            position_right = right_motor.position

            # Calculate elapsed time since previous measurement
            elapsed = current_time - start_time
            time_delta = current_time - previous_time

            # Total rotations
            rotations_left = position_left / 360
            rotations_right = position_right / 360

            # Rotations per second
            rps_left = ((position_left - previous_left) / 360) / time_delta
            rps_right = ((position_right - previous_right) / 360) / time_delta

            # Save data
            writer.writerow([
                elapsed,
                position_left,
                position_right,
                rotations_left,
                rotations_right,
                rps_left,
                rps_right
            ])

            file.flush()

            # Store values for next measurement
            previous_left = position_left
            previous_right = position_right
            previous_time = current_time

            time.sleep(0.1)

    finally:
        # Always stop the motors
        tank_drive.off()

print("Measurement complete.")
print("Data saved to motor_data.csv")
