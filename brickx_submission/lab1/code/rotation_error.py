#!/usr/bin/env python3

import csv
import math
import time
from ev3dev2.motor import MoveTank, OUTPUT_A, OUTPUT_B
from ev3dev2.sensor import INPUT_3
from ev3dev2.sensor.lego import GyroSensor

# Hardware Setup Parameters
WHEEL_RADIUS = 0.056 / 2.0   # 0.028 m (28 mm)
WHEEL_SEPARATION = 0.138    # 0.138 m (138 mm)

tank_drive = MoveTank(OUTPUT_A, OUTPUT_B)
left_motor = tank_drive.left_motor
right_motor = tank_drive.right_motor
gyro = GyroSensor(INPUT_3)

def run_rotation_test(commanded_turn_deg, motor_speed=30, dt=0.02):
    # Sensor Initialization
    gyro.reset()
    time.sleep(1) # Allow gyro time to calibrate baseline zero
    
    prev_left = left_motor.position
    prev_right = right_motor.position
    
    encoder_theta_rad = 0.0

    filename = "rotationerror{}deg_speed{}.csv".format(commanded_turn_deg, motor_speed)
    with open(filename, "w", newline="") as file:
        writer = csv.writer(file)
        # Header setup
        writer.writerow([
            "timestamp_s",
            "commanded_deg",
            "encoder_theta_deg",
            "gyro_theta_deg",
            "encoder_error_deg",
            "gyro_error_deg"
        ])
        
        start_time = time.time()
        
        if commanded_turn_deg >= 0:
            tank_drive.on(-motor_speed, motor_speed)
        else:
            tank_drive.on(motor_speed, -motor_speed)

        target_rad = math.radians(abs(commanded_turn_deg))
        
        while abs(encoder_theta_rad) < target_rad:
            loop_start = time.time()
            elapsed_time = loop_start - start_time
            
            # Read motor encoder positions
            new_left = left_motor.position
            new_right = right_motor.position
            
            # Calculate distance moved by each wheel in meters
            left_traveled = math.radians(new_left - prev_left) * WHEEL_RADIUS
            right_traveled = math.radians(new_right - prev_right) * WHEEL_RADIUS
            
            prev_left = new_left
            prev_right = new_right
            
            # Update kinematics: d_theta = (d_right - d_left) / L
            delta_theta = (right_traveled - left_traveled) / WHEEL_SEPARATION
            encoder_theta_rad += delta_theta
            
            # Conversions for logging
            encoder_theta_deg = math.degrees(encoder_theta_rad)
            gyro_theta_deg = float(gyro.angle)
            
            encoder_error = encoder_theta_deg - commanded_turn_deg
            gyro_error = gyro_theta_deg - commanded_turn_deg
            
            # Write line entry to CSV
            writer.writerow([
                "{:.3f}".format(elapsed_time),
                commanded_turn_deg,
                "{:.3f}".format(encoder_theta_deg),
                "{:.3f}".format(gyro_theta_deg),
                "{:.3f}".format(encoder_error),
                "{:.3f}".format(gyro_error)
            ])
            
            # Loop rate control
            time_spent = time.time() - loop_start
            if time_spent < dt:
                time.sleep(dt - time_spent)

        tank_drive.stop()
        
        # Log final resting values after motors come to a full stop
        time.sleep(0.5)
        final_elapsed = time.time() - start_time
        final_encoder_deg = math.degrees(encoder_theta_rad)
        final_gyro_deg = float(gyro.angle)
        
        writer.writerow([
            "{:.3f}".format(final_elapsed),
            commanded_turn_deg,
            "{:.3f}".format(final_encoder_deg),
            "{:.3f}".format(final_gyro_deg),
            "{:.3f}".format(final_encoder_deg - commanded_turn_deg),
            "{:.3f}".format(final_gyro_deg - commanded_turn_deg)
        ])

if __name__ == "__main__":
    run_rotation_test(commanded_turn_deg=90, motor_speed=15)