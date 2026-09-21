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
thershold = 40
# def aggression():
#     while True:
#         left = left_sensor.ambient_light_intensity
#         right = right_sensor.ambient_light_intensity
#         left_velocity = left
#         right_velocity = right
#         if max(right,left) > thershold:
#             break

#         tank.on(
#             left_speed=right_velocity,
#             right_speed=left_velocity
#         )
#     tank.off()
    
def aggression():
    while True:
        left = left_sensor.ambient_light_intensity
        right = right_sensor.ambient_light_intensity
        # we want to move towards from the light source and
        # hence we need the sensor closer to light to have 
        # slower speed than the one away from the source
        left_velocity = right
        right_velocity = left
        tank.on(
            left_speed=left_velocity,
            right_speed=right_velocity
        )
        
    

def main():
    aggression()

if __name__ == "__main__":
    main()

