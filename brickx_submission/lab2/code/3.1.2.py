#!/usr/bin/env python3
import sys
import math
from time import sleep
from ev3dev2.motor import LargeMotor, OUTPUT_A, OUTPUT_C
from ev3dev2.sensor import INPUT_1
from ev3dev2.sensor.lego import TouchSensor
from Kinematics import forward_kinematics, numerical_solution, inverse_kinematics

m1 = LargeMotor(OUTPUT_A)
m2 = LargeMotor(OUTPUT_C)
ts = TouchSensor(INPUT_1)

L1, L2 = 10.0, 10.8
SPEED = 5


def current_xy():
    a1 = math.radians(m1.position)   # LargeMotor: 360 counts = 360 deg
    a2 = math.radians(m2.position)
    return forward_kinematics(L1, L2, a1, a2)


def solve(target, method):
    x, y = target
    if method == "analytical":
        return inverse_kinematics(L1, L2, x, y)
    guess = [math.atan2(x, y) - 0.5, 1.0]    # non-singular, a2 > 0 branch
    return numerical_solution(target, L1, L2, guess)


def move_to(a1, a2):
    m1.on_to_position(SPEED,math.degrees(a1))
    m2.on_to_position(SPEED,math.degrees(a2))


def go_to(target, method):
    a1, a2 = solve(target, method)
    print("%s: target=%s angles(deg)=(%.2f, %.2f)"
          % (method, target, math.degrees(a1), math.degrees(a2)))
    move_to(a1, a2)
    print("encoder-based position = (%.2f, %.2f)  <- also measure with a ruler"
          % tuple(current_xy()))


def record_point():
    ts.wait_for_pressed()
    sleep(0.05)
    p = current_xy()
    ts.wait_for_released()
    sleep(0.3)
    return p


def midpoint(method):
    m1.off(brake=False)       # let you move the arm by hand
    m2.off(brake=False)
    print("Move to point 1 and press the sensor")
    p1 = record_point()
    print("Move to point 2 and press the sensor")
    sleep(0.3)
    p2 = record_point()
    sleep(0.3)
    mid = [(p1[0] + p2[0]) / 2, (p1[1] + p2[1]) / 2]
    print("P1=%s P2=%s midpoint=%s" % (p1, p2, mid))
    go_to(mid, method)


if __name__ == "__main__":
    m1.reset()
    m2.reset()    # robot must start at (0, L1+L2)
    
    midpoint("analytical")