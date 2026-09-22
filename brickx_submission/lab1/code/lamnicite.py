#!/usr/bin/env python3

from ev3dev2.motor import LargeMotor, OUTPUT_A, OUTPUT_B
import time
from ev3dev2.motor import MoveTank, OUTPUT_A, OUTPUT_B, SpeedPercent
import math
import csv

WHEEL_RADIUS = 0.056/2  # meters
WHEEL_BASE = 0.138  # meters

# Lamnicite
A = 0.5  # meters
B = 0.5  # meters

Speed = 0.2  # m/s

loops = 1

dt = 0.05

left_motor = LargeMotor(OUTPUT_A)
right_motor = LargeMotor(OUTPUT_B)

left_motor.position = 0
right_motor.position = 0

def curve_dev(u):
    # x(t) = A * sin(t)
    # y(t) = B * sin(t) * cos(t)

    x_dot = A * math.cos(u)
    y_dot = B * math.cos(2 * u)

    x_ddot = -A * math.sin(u)
    y_ddot = -2 * B * math.sin(2 * u)

    return x_dot, y_dot, x_ddot, y_ddot

def curve(u):
    x_dot, y_dot, x_ddot, y_ddot = curve_dev(u)

    kappa = (x_dot * y_ddot - y_dot * x_ddot) / ((x_dot ** 2 + y_dot ** 2) ** (3 / 2))

    return kappa

def calc_motor_speed(v):
    ang_vel = v / WHEEL_RADIUS
    return math.degrees(ang_vel)




start_time = time.time()

u = 0.0

tot_u = loops * 2 * math.pi


while u < tot_u:
    cur_time = time.time()
    t = cur_time - start_time

    x_dot, y_dot, x_ddot, y_ddot = curve_dev(u)

    ds_du = math.sqrt(x_dot ** 2 + y_dot ** 2)

    du_dt = Speed / ds_du

    kappa = curve(u)

    v_left = Speed * (1 - (WHEEL_BASE / 2) * kappa)
    v_right = Speed * (1 + (WHEEL_BASE / 2) * kappa)

    dps_left = calc_motor_speed(v_left)
    dps_right = calc_motor_speed(v_right)

    left_motor.run_forever(speed_sp=dps_left)
    right_motor.run_forever(speed_sp=dps_right)

    u += du_dt * dt

    time.sleep(dt)

left_motor.stop()
right_motor.stop()