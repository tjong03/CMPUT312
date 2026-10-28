#!/usr/bin/env python3
import math
import sys
import time
from time import sleep
from ev3dev2.motor import LargeMotor, OUTPUT_A, OUTPUT_C
from Kinematics import inverse_kinematics, forward_kinematics

# Init Motors
m1 = LargeMotor(OUTPUT_A)
m2 = LargeMotor(OUTPUT_C)

L1 = 10.0   
L2 = 10.8   

HOME_X = 0.0
HOME_Y = 20.0

# initial angle offsets for (0, 20)
init_a1, init_a2 = inverse_kinematics(L1, L2, HOME_X, HOME_Y)
OFFSET_1 = math.degrees(init_a1)
OFFSET_2 = math.degrees(init_a2)

def is_in_workspace(x, y):
    distance = math.hypot(x, y)
    r_max = L1 + L2
    r_min = abs(L1 - L2)
    return (r_min - 0.01) <= distance <= (r_max + 0.01) and y >= 0.0

def move_to_start(a1, a2):
    """get to the initial starting point."""
    target_deg1 = math.degrees(a1) - OFFSET_1
    target_deg2 = math.degrees(a2) - OFFSET_2
    
    m1.on_to_position(speed=10, position=target_deg1, block=False)
    m2.on_to_position(speed=10, position=target_deg2, block=True)

def draw_straight_line_smooth(p1, p2, step_resolution=0.25, max_speed=20.0):
    """
    Calculates steps based on physical distance and tracks waypoints dynamically.
    The max_speed parameter caps how fast the motors are allowed to spin.
    """
    x1, y1 = p1
    x2, y2 = p2
    
    distance = math.hypot(x2 - x1, y2 - y1)
    num_steps = max(1, int(distance / step_resolution))
    
    trajectory = []
    
    # Pre-calculate joint angles for the path
    for i in range(num_steps + 1):
        t = i / float(num_steps)
        x_target = x1 + t * (x2 - x1)
        y_target = y1 + t * (y2 - y1)
        
        if not is_in_workspace(x_target, y_target):
            print("ABORTED: ({:.2f}, {:.2f}) outside the workspace".format(x_target, y_target))
            return False
            
        a1, a2 = inverse_kinematics(L1, L2, x_target, y_target)
        target_deg1 = math.degrees(a1) - OFFSET_1
        target_deg2 = math.degrees(a2) - OFFSET_2
        trajectory.append((target_deg1, target_deg2))
        
    print("Distance: {:.2f} | Steps: {} | Max Speed: {} | Tracking path...".format(distance, num_steps, max_speed))

    Kp = 1.5  
    TOLERANCE = 4.0  # Error tolerance in degrees for both motors for stopping the loop
    
    last_speed1 = 0.0
    last_speed2 = 0.0
    
    # track wp
    for target_deg1, target_deg2 in trajectory:
        while True:
            # Check position
            err1 = target_deg1 - m1.position
            err2 = target_deg2 - m2.position
            
            if abs(err1) < TOLERANCE and abs(err2) < TOLERANCE:
                break
                
            speed1 = max(min(Kp * err1, max_speed), -max_speed)
            speed2 = max(min(Kp * err2, max_speed), -max_speed)
            
            # Prevent EV3 bus flooding
            if abs(speed1 - last_speed1) > 2.0:
                m1.on(speed1)
                last_speed1 = speed1
                
            if abs(speed2 - last_speed2) > 2.0:
                m2.on(speed2)
                last_speed2 = speed2
            
            sleep(0.02)
            
    m1.off(brake=True)
    m2.off(brake=True)

    # ensure end at the exact final position
    final_a1, final_a2 = inverse_kinematics(L1, L2, p2[0], p2[1])
    move_to_start(final_a1, final_a2)
    
    return True

# Deprecated: This function is no longer used due to issues with ssh terminal to brick connection, but kept for reference.
def parse_args(argv):
    """Usage: part1.1.py x1 y1 x2 y2  ->  ([x1, y1], [x2, y2]), or None (after printing why) if invalid."""
    usage = "Usage: python3 part1.1.py x1 y1 x2 y2   (e.g. python3 part1.1.py 10 10 -10 10)"
    if len(argv) != 5:
        print("Expected 4 values (x1 y1 x2 y2), got {}.\n{}".format(len(argv) - 1, usage))
        return None
    try:
        x1, y1, x2, y2 = [float(a) for a in argv[1:5]]
    except ValueError:
        print("All four values must be numbers.\n" + usage)
        return None
    for name, (x, y) in (("Start", (x1, y1)), ("End", (x2, y2))):
        if not is_in_workspace(x, y):
            print("{} point ({:.2f}, {:.2f}) is outside the workspace (reach {:.2f} to {:.2f}).".format(
                name, x, y, abs(L1 - L2), L1 + L2))
            return None
    return [x1, y1], [x2, y2]

def main():
    #* CHOOSE POINTS TO DRAW HERE
    points = [[10, 10], [-10, 10]] 
    if points is None:
        return
    start_point, end_point = points

    print("Line from ({:.2f}, {:.2f}) to ({:.2f}, {:.2f})".format(
        start_point[0], start_point[1], end_point[0], end_point[1]))
    print("Ensure arm is positioned at (0, 20). Starting in 3 seconds...")
    sleep(3.0)
    
    m1.reset()
    m2.reset()
    
    print("Checking start position...")
    if not is_in_workspace(start_point[0], start_point[1]) or not is_in_workspace(end_point[0], end_point[1]):
        print("One or both points are out of bounds. Exiting.")
        return

    print("Moving end-effector to start position...")
    a1_start, a2_start = inverse_kinematics(L1, L2, start_point[0], start_point[1])
    move_to_start(a1_start, a2_start)
    sleep(1.0)
    
    print("Drawing straight line...")
    draw_straight_line_smooth(start_point, end_point, step_resolution=0.90, max_speed=5.0)
    print("Line drawing complete.")

if __name__ == "__main__":
    main()