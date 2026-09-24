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
MAX_SPEED = 60
def curiosity():
    FLAG = False
    while True:
        left = left_sensor.ambient_light_intensity
        right = right_sensor.ambient_light_intensity
        left_velocity = max(0, MAX_SPEED - left)
        right_velocity = max(0, MAX_SPEED - right)
        if max(right,left) > thershold:
            tank.off()
            tank.on_for_seconds(
                left_speed=30,
                right_speed=0,
                seconds = 1
            )
            
            FLAG = True
        if FLAG:
            tank.off()
            tank.on(left_speed = 30, right_speed = 30)
        else:
            tank.on(
                left_speed=left_velocity,
                right_speed=right_velocity
            )
        
    
    
        
    

def main():
    curiosity()

if __name__ == "__main__":
    main()

