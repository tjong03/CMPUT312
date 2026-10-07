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
from Kinematics import numerical_solution, inverse_kinematics, forward_kinematics


m1 = LargeMotor(OUTPUT_A)
m2 = LargeMotor(OUTPUT_C)
ts = TouchSensor(INPUT_1)

SPEED = 5

L2 = 10.8
L1 = 10

#TODO add the target
target = [0, 20.8]
# iterations for the numerical method
iterations = 5

def calcxy(angle1, angle2):
    a1 = math.radians(angle1)
    a2 = math.radians(angle2)
    return forward_kinematics(L1, L2, a1, a2)

def caculate_angle(position, count_per_rot):
    return position * (360/count_per_rot)

def solve(target, method):
    x, y = target
    if method == "analytical":
        return inverse_kinematics(L1, L2, x, y)
    guess = [math.atan2(x, y) - 0.5, 1.0]  
    return numerical_solution(target, L1, L2, guess)

def move_to(a1,a2):
    m1.on_to_position(SPEED, math.degrees(a1))
    m2.on_to_position(SPEED, math.degrees(a2))

def go_to(target, method):
    a1, a2 = solve(target, method)
    print("%s: target=%s angles(deg)=(%.2f, %.2f)"
          % (method, target, math.degrees(a1), math.degrees(a2)))
    move_to(a1, a2)
    print("encoder-based position = (%.2f, %.2f)  <- also measure with a ruler"
          % tuple(calcxy(m1.position, m2.position)))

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

        m1.on_for_degrees(speed=SPEED, degrees=delta1)
        m2.on_for_degrees(speed=SPEED, degrees=delta2)
    
    final_angle_1= math.radians(m1.position)
    final_angle_2 = math.radians(m2.position)
    return [final_angle_1, final_angle_2]

def main():
    m1.reset()
    m2.reset()
    print("start")
    #move_numerical_method()
    go_to([float(target[0]), float(target[1])], "numerical")


if __name__ == "__main__":
    main()


