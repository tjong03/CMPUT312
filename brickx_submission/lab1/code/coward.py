#!/usr/bin/env python3

from time import sleep
from ev3dev2.motor import LargeMotor, OUTPUT_A, OUTPUT_B, SpeedPercent, MoveTank
# Import the INPUT ports you plan to use for your sensors here:
from ev3dev2.sensor import INPUT_1, INPUT_2
# Remove OUTPUT_C and OUTPUT_D from this import:
from ev3dev2.sensor.lego import TouchSensor, ColorSensor
from ev3dev2.led import Leds
from ev3dev2.display import Display
import csv
import time

# Rotate both tank wheels one full rotation.
# This makes each wheel turn 360 degrees in the same direction.

left_sensor = ColorSensor(INPUT_1)
right_sensor = ColorSensor(INPUT_2)
tank = MoveTank(OUTPUT_A, OUTPUT_B)

def aggression():
    k_constant = 1.0
    base_speed = 30
    left = left_sensor.ambient_light_intensity
    right = right_sensor.ambient_light_intensity
    e = left - right
    print(f"L: {left}, R: {right}, e: {e}")
    print(f"Motor L: {left_velocity}, Motor R: {right_velocity}")
    # if e > 0 then source on left else on right
    left_velocity = base_speed
    right_velocity = base_speed
    if e > 0:
        left_velocity = base_speed - k_constant * e
        right_velocity = base_speed + k_constant * e
    else:
        left_velocity = base_speed + k_constant * e
        right_velocity = base_speed - k_constant * e
    
    tank.on_for_seconds(
        left_speed=left_velocity,
        right_speed=right_velocity,
        seconds=4
    )

    
        
    

def main():
    aggression()

if __name__ == "__main__":
    main()

