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


ts = TouchSensor(INPUT_1)

m1 = LargeMotor(OUTPUT_A)
m2 = LargeMotor(OUTPUT_C)
L2 = 10.8
L1 = 10
speed = 5
def caculatex(angle1, angle2, l):
    return l*math.cos(angle1 + angle2) 

def caculatey(angle1, angle2, l):
    return l*math.sin(angle1 + angle2)
def caculate_angle(position, count_per_rot):
    return position * (360/count_per_rot)


def main(angle1, angle2):
    
    print("start")


    m1.on_for_degrees(speed=speed, degrees=angle1)
    m2.on_for_degrees(speed=speed, degrees=angle2)
    final_angle_1= math.radians(caculate_angle(m1.position,m1.count_per_rot))
    final_angle_2 = math.radians(caculate_angle(m2.position,m2.count_per_rot))
    print(f"(x,y) = ({caculatex(final_angle_1, 0)+caculatex(final_angle_1, final_angle_2)} {caculatey(final_angle_1, 0)+caculatey(final_angle_1, final_angle_2)}")
    

if __name__ == "__main__":
    main(30,30)
    main(-30,-30)
    main(90,25)

