#!/usr/bin/env python3

from time import sleep

from ev3dev2.motor import LargeMotor, OUTPUT_A, OUTPUT_B, SpeedPercent, MoveTank
from ev3dev2.sensor import INPUT_3
from ev3dev2.sensor.lego import TouchSensor
from ev3dev2.led import Leds
import csv
import time
import math
from ev3dev2.sensor.lego import GyroSensor

commands = [[80,60,2],[60,60,1],[-50,80,1]]
#commands = [[50,50,2], [25, -25, 0.84489*2], [50, 50, 2]]
tank_drive = MoveTank(OUTPUT_A, OUTPUT_B)

wheel_radius = 0.056/2
wheel_seperation = 0.138
left_motor =  tank_drive.left_motor
right_motor = tank_drive.right_motor

gyro = GyroSensor(INPUT_3)

def main():
    
    prev_right = right_motor.position
    prev_left = left_motor.position
    x_position = 0
    y_position = 0
    gyro.reset()
    delta_theta = 0

    for command in commands:
        tank_drive.on_for_seconds(command[0], command[1], command[2])

        new_right = right_motor.position
        new_left = left_motor.position
        
        right_traveled = math.radians(new_right - prev_right) * wheel_radius
        left_traveled = math.radians(new_left - prev_left) * wheel_radius
        
        delta_theta_change = (right_traveled - left_traveled) / wheel_seperation
        mid_theta = delta_theta + delta_theta_change / 2

        distance = (right_traveled + left_traveled) / 2

        x_position += distance * math.cos(mid_theta)
        y_position += distance * math.sin(mid_theta)
        prev_right = new_right
        prev_left = new_left
        delta_theta += delta_theta_change
    with open("motor_data.csv", "w", newline="") as file:
        writer = csv.writer(file)

        
        writer.writerow([
           "x_position",
           "y_position",
           "theta",
           "gryo_theta"
        ])

     
        writer.writerow([
            x_position, 
            y_position, 
            delta_theta,
            gyro.angle
        ])


if __name__ == "__main__":
    main()