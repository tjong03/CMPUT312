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

    # The Intersection point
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

    # Point on Line 1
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
    sleep(2)

    # Point on Line 2
    while True:
            if ts.is_pressed:
                
                angle1 = math.radians(m1.position)
                angle2 = math.radians(m2.position)
    
                x3 = L1 * math.cos(angle1) + L2 * math.cos(angle1 + angle2)
                y3 = L1 * math.sin(angle1) + L2 * math.sin(angle1 + angle2)
    
                print("Motor angles 3:", m1.position, m2.position)
                print("Joint angles 3:", math.degrees(angle1), math.degrees(angle2))
                print("Position 3:", y3, x3) # (x,y) positions are flipped
                break


    v31 = (y3-y1, x3-x1)
    v21 = (y2-y1, x2-x1)
    dot = v31[0] * v21[0] + v31[1] * v21[1] # dot product

    mag31 = math.sqrt(v31[0]**2 + v31[1]**2)
    mag21 = math.sqrt(v21[0]**2 + v21[1]**2)

    angle = math.acos(dot / (mag31 * mag21))
    angle_degrees = math.degrees(angle)

    print("Final angle = " + str(angle_degrees))

    
if __name__ == "__main__":
    main()
