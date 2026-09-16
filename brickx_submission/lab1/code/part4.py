
from time import sleep

from ev3dev2.motor import LargeMotor, OUTPUT_A, OUTPUT_B, SpeedPercent, MoveTank
from ev3dev2.sensor import INPUT_1
from ev3dev2.sensor.lego import TouchSensor
from ev3dev2.led import Leds
import csv
import time
import math
commands = [[80,60,2],[60,60,1],[-50,80,1]]
tank_drive = MoveTank(OUTPUT_A, OUTPUT_B)

wheel_radius = 15.5
wheel_seperation = 10
left_motor =  tank_drive.left_motor
right_motor = tank_drive.right_motor
prev_right = right_motor.position
prev_left = left_motor.position


def commands(matrix):

    for command in matrix:
        tank_drive.on_for_seconds(command[0], command[1], command[2])

    new_right = right_motor.position
    new_left = left_motor.position
    
    right_traveled = math.radians(new_right- prev_right) * wheel_radius
    left_traveled = math.radians(new_left-prev_left) * wheel_radius
    delta_theta = (right_traveled - left_traveled) / wheel_seperation
    distance = (right_traveled + left_traveled) / 2
    x_position = distance * math.cos(delta_theta)
    y_position = distance * math.sin(delta_theta)


    with open("motor_data.csv", "w", newline="") as file:
        writer = csv.writer(file)

    # Header
    writer.writerow([
       "x_position",
       "y_position",
       "theta"
    ])

    writer.writerow([
                    x_position,y_position, delta_theta
                ])
    
    file.flush()