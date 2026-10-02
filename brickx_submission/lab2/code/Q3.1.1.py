from Kinematics import numerical_solution, inverse_kinematics
#!/usr/bin/env python3
import math
from time import sleep
from ev3dev2.motor import LargeMotor, OUTPUT_A, OUTPUT_B, SpeedPercent, MoveTank, Motor
from ev3dev2.sensor import INPUT_1, INPUT_2, INPUT_3 
from ev3dev2.sensor.lego import TouchSensor, ColorSensor
from ev3dev2.led import Leds
from ev3dev2.display import Display
import csv
import time
from ev3dev2.motor import LargeMotor, OUTPUT_B, OUTPUT_A, OUTPUT_C
from ev3dev2.sensor.lego import TouchSensor


m1 = LargeMotor(OUTPUT_A)
m2 = LargeMotor(OUTPUT_C)

speed = 5

L2 = 10.8
L1 = 10

#TODO add the target
target = []
# iterations for the numerical method
iterations = 5
def caculate_angle(position, count_per_rot):
    return position * (360/count_per_rot)


def move_numerical_method():
    initial_1 = m1.position
    initial_2 = m2.position
    guess = [2, 2]
    for _ in range(iterations):
        guess = numerical_solution(target, L1, L2, guess)
        
        cur_1 = m1.position
        cur_2 = m2.position
        
        # gets the desired postion by motor
        desired_1 = math.degrees(guess[0])
        desired_2 = math.degrees(guess[1])

        # calculates the distance we want to move the motors
        delta1 = desired_1 - cur_1
        delta2 = desired_2 - cur_2

        m1.on_for_degrees(speed=speed, degrees=delta1)
        m2.on_for_degrees(speed=speed, degrees=delta2)
    
    final_angle_1= math.radians(m1.position)
    final_angle_2 = math.radians(m2.position)
    return [final_angle_1, final_angle_2]

def main(angle1, angle2):
    
    print("start")
    move_numerical_method()





