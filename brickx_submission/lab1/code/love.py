#!/usr/bin/env python3
from time import sleep
from ev3dev2.motor import LargeMotor, OUTPUT_A, OUTPUT_B, SpeedPercent, MoveTank
from ev3dev2.sensor import INPUT_1, INPUT_2
# Remove OUTPUT_C and OUTPUT_D from this import:
from ev3dev2.sensor.lego import TouchSensor, ColorSensor
from ev3dev2.led import Leds
from ev3dev2.display import Display
import csv
import time

left_sensor = ColorSensor(INPUT_1)
right_sensor = ColorSensor(INPUT_2)
tank = MoveTank(OUTPUT_A, OUTPUT_B)
thershold = 40 # Max light intesnity
MAX_SPEED = 60

def love():
    while True:
        left = left_sensor.ambient_light_intensity
        right = right_sensor.ambient_light_intensity
        left_velocity = max(0, MAX_SPEED - left)
        right_velocity = max(0, MAX_SPEED - right)
        if max(right, left) > thershold:
            break

        tank.on(
            left_speed=left_velocity,
            right_speed=right_velocity
        )
    tank.off()
    

def main():
    love()

if __name__ == "__main__":
    main()

