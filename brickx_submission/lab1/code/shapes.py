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


def straight_line(distance, speed=50):
    rotations = distance / (math.pi * WHEEL_DIAM)
    
    #print(f"Driving straight: {distance}m ({rotations:.2f} rotations)")
    tank_drive.on_for_rotations(speed, speed, rotations)

def circle(radius, speed=50):
    
    outer_radius = radius + WHEEL_BASE / 2
    inner_radius = radius - WHEEL_BASE / 2
    
    outer_distance = 2 * math.pi * outer_radius
    inner_distance = 2 * math.pi * inner_radius
    
    outer_rotations = outer_distance / (math.pi * WHEEL_DIAM)
    inner_rotations = inner_distance / (math.pi * WHEEL_DIAM)
    
    speed_ratio = outer_rotations / inner_rotations
    
    inner_speed = speed
    outer_speed = speed * speed_ratio
    
    
    # Cap speeds at 100
    max_speed = max(inner_speed, outer_speed)
    if max_speed > 100:
        inner_speed = (inner_speed / max_speed) * 100
        outer_speed = (outer_speed / max_speed) * 100
    
    #print(f"Drawing circle: radius={radius}m, speeds L={inner_speed:.1f}% R={outer_speed:.1f}%")
    
    
    tank_drive.on_for_rotations(
        left_speed=SpeedPercent(inner_speed),
        right_speed=SpeedPercent(outer_speed),
        rotations=outer_rotations  # Use outer wheel rotations as reference
    )

def turn(angle_degrees, speed=30, clockwise=True):
    # Distance traveled by each wheel = (WHEEL_BASE × angle_radians) / 2
    
    angle_radians = math.radians(angle_degrees)
    wheel_distance = (WHEEL_BASE * angle_radians) / 2
    
    rotations = wheel_distance / (math.pi * WHEEL_DIAM)
    
    #print(f"Turning: {angle_degrees}° ({rotations:.2f} rotations)")
    
    if clockwise:
        tank_drive.on_for_rotations(
            left_speed=SpeedPercent(speed),
            right_speed=SpeedPercent(-speed),
            rotations=rotations
        )
    else:
        tank_drive.on_for_rotations(
            left_speed=SpeedPercent(-speed),
            right_speed=SpeedPercent(speed),
            rotations=rotations
        )
 
 
def rectangle(width, height, speed=50):
    
    sides = [width, height, width, height]
    
    for i, side_length in enumerate(sides):
        straight_line(side_length, speed)
        
        if i < len(sides) - 1:
            turn(90, speed=speed*0.6, clockwise=True)
            time.sleep(0.1)  # Small delay for stability
 

if __name__ == "__main__":
    straight_line(1, speed=50)

    circle(0.5, speed=25)

    rectangle(1, 0.5, speed=25)

    