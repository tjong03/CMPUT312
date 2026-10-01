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

START_ANGLE_1 = 51.96
START_ANGLE_2 = 14.95

def main():
    print("start")
    while True:
        if ts.is_pressed:
            #angle1 = math.radians(m1.position - START_ANGLE_1)
            #angle2 = math.radians(m2.position - START_ANGLE_2)
            angle1 = math.radians(m1.position + START_ANGLE_1)
            angle2 = math.radians(m2.position + START_ANGLE_2)

            x = L1 * math.cos(angle1) + L2 * math.cos(angle1 + angle2)
            y = L1 * math.sin(angle1) + L2 * math.sin(angle1 + angle2)

            print("Motor angles:", m1.position, m2.position)
            print("Joint angles:", math.degrees(angle1), math.degrees(angle2))
            print("Position:", x, y)
            
 





    

if __name__ == "__main__":
    main()

    