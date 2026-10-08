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

def main():
    print("start")
    m1.reset()
    m2.reset()

    # Point 1
    while True:
        if ts.is_pressed:
            
            angle1 = math.radians(m1.position)
            angle2 = math.radians(m2.position)

            x1 = L1 * math.cos(angle1) + L2 * math.cos(angle1 + angle2)
            y1 = L1 * math.sin(angle1) + L2 * math.sin(angle1 + angle2)

            print("Motor angles 1:", m1.position, m2.position)
            print("Joint angles 1:", math.degrees(angle1), math.degrees(angle2))
            print("Position 1:", y1, x1) # (x,y) positions are flipped
            break

    sleep(2)

    # point 2
    while True:
        if ts.is_pressed:
            
            angle1 = math.radians(m1.position)
            angle2 = math.radians(m2.position)

            x2 = L1 * math.cos(angle1) + L2 * math.cos(angle1 + angle2)
            y2 = L1 * math.sin(angle1) + L2 * math.sin(angle1 + angle2)

            print("Motor angles 2:", m1.position, m2.position)
            print("Joint angles 2:", math.degrees(angle1), math.degrees(angle2))
            print("Position 2:", y2, x2) # (x,y) positions are flipped
            break

    distance = math.sqrt((x2-x1)**2 + (y2-y1)**2)
    print("distance = " + str(distance))
    
if __name__ == "__main__":
    main()

    