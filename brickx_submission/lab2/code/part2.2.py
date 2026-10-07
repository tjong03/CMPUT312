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



def main(angle1, angle2):
    m1.reset()
    m2.reset()      

    print("Returning to starting position...")

    m1.on_for_degrees(SpeedPercent(speed), angle1)
    m2.on_for_degrees(SpeedPercent(speed), angle2)


    x = (
        L1 * math.cos(math.radians(angle1))
        + L2 * math.cos(math.radians(angle1 + angle2))
    )   

    y = (
        L1 * math.sin(math.radians(angle1))
        + L2 * math.sin(math.radians(angle1 + angle2))
    )
    # X and y are flipped
    print(m1.position, m2.position)
    print(y,x)


if __name__ == "__main__":
    main(90,90)
    #main(90,-50)
    #main(30, 30)
    #main(90, 90)