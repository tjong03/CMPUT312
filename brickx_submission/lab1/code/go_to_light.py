#!/usr/bin/env python3

from time import sleep
from ev3dev2.motor import LargeMotor, OUTPUT_A, OUTPUT_B, SpeedPercent, MoveTank
from ev3dev2.sensor import INPUT_1
from ev3dev2.sensor.lego import TouchSensor
from ev3dev2.sensor.lego import LightSensor
from ev3dev2.sensor import OUTPUT_C, OUTPUT_D
from ev3dev2.led import Leds
from ev3dev2.display import Display
import csv
import time

# Rotate both tank wheels one full rotation.
# This makes each wheel turn 360 degrees in the same direction.

left_sensor = LightSensor(INPUT_C)
right_sensor = LightSensor(INPUT_D)
tank = MoveTank(OUTPUT_A, OUTPUT_B)

def go_to_light():
    inital_val_left = left_sensor.ambient_light_intensity
    initial_val_right = right_sensor.ambient_light_intensity
    FLAG = False
    while True:
        left_light = left_sensor.ambient_light_intensity
        right_light = right_sensor.ambient_light_intensity
        if right_light <= initial_val_right:
            continue
        if FLAG:
            break
        FLAG = True
        left_speed = left_light
        right_speed = right_light
        tank.on(
            left_speed=left_speed,
            right_speed=right_speed,
            seconds=4
        )
    
        
    

def main():
    go_to_light()

if __name__ == "__main__":
    main()

