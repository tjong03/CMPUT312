#!/usr/bin/env python3

from time import sleep

from ev3dev2.motor import LargeMotor, OUTPUT_A, OUTPUT_B, SpeedPercent, MoveTank
from ev3dev2.sensor import INPUT_1
from ev3dev2.sensor.lego import TouchSensor
from ev3dev2.led import Leds
from ev3dev2.display import Display
import csv
import time

# Rotate both tank wheels one full rotation.
# This makes each wheel turn 360 degrees in the same direction.

def main():
    tank = MoveTank(OUTPUT_A, OUTPUT_B)
    tank.on_for_rotations(
        left_speed=SpeedPercent(30),
        right_speed=SpeedPercent(30),
        rotations=1,
    )

    display = Display()
    display.clear()
    display.draw.text((0, 0), f"Left: {tank.left_motor.position}")
    display.draw.text((0, 20), f"Right: {tank.right_motor.position}")

    display.update()

if __name__ == "__main__":
    main()

