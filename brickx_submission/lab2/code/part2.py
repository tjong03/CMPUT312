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
m1 = LargeMotor(OUTPUT_A)
m2 = LargeMotor(OUTPUT_C)

def main(angle1, angle2):
    m1.reset()
    m2.reset()
    
    m1.on_for_degrees(speed=5, degrees=angle1)
    m2.on_for_degrees(speed=5, degrees=angle2)

   


if __name__ == "__main__":
    main(30,30)