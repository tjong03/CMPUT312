#!/usr/bin/env python3

from ev3dev2.motor import MoveTank, OUTPUT_A, OUTPUT_B, SpeedPercent
from ev3dev2.sensor.lego import ColorSensor
from ev3dev2.sensor import INPUT_1, INPUT_4
import time
import math


WHEEL_DIAM = 0.056  # meters
WHEEL_BASE = 0.138  # meters
# rotation for 90 degree
rotations = WHEEL_BASE / (2 * WHEEL_DIAM)
tank_drive = MoveTank(OUTPUT_A, OUTPUT_B)



def draw_circle(duration=5, speed_left=30, speed_right=60):
    # curve
    tank_drive.on_for_seconds(speed_left, speed_right, duration)

def draw_rectangle():
    for _ in range(4):
        tank_drive.on_for_seconds(50, 50, 1.5) # Straight
        # 90 degree point turn
        rotations_for_90_spin = WHEEL_BASE / (WHEEL_DIAM * 4)
        tank_drive.on_for_rotations(
            left_speed=SpeedPercent(15), 
            right_speed=SpeedPercent(-15), 
            rotations=rotations_for_90_spin
        )
if __name__ == "__main__":
    #draw_circle() # Works!
    draw_rectangle() # works!

    