from ev3dev2.motor import MoveTank, OUTPUT_B, OUTPUT_C
from ev3dev2.sensor.lego import ColorSensor
from ev3dev2.sensor import INPUT_1, INPUT_4
import time
import math

tank_drive = MoveTank(OUTPUT_B, OUTPUT_C)


def draw_circle(duration=5, speed_left=30, speed_right=60):
    # curve
    tank_drive.on_for_seconds(speed_left, speed_right, duration)

def draw_rectangle():
    for _ in range(4):
        tank_drive.on_for_seconds(50, 50, 1.5) # Straight
        # 90 degree point turn
        tank_drive.on_for_seconds(30, -30, 0.5) 

if __name__ == "__main__":
    draw_circle()
    # draw_rectangle()