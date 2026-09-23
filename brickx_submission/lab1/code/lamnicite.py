#!/usr/bin/env python3

from ev3dev2.motor import MoveTank, OUTPUT_A, OUTPUT_B, SpeedPercent
import math
import time
 

WHEEL_RADIUS = 0.056 / 2  # m
WHEEL_BASE = 0.138  # m
 

a = 0.1 # m
SPEED = 0.25  # m/s 
dt = 0.05  # s
 
tank_drive = MoveTank(OUTPUT_A, OUTPUT_B)
 
 
def lemniscate_curve(t):
    sin_t = math.sin(t)
    cos_t = math.cos(t)
    sin2_t = sin_t ** 2
    cos2_t = cos_t ** 2
    denom = 1 + sin2_t
    denom2 = denom ** 2
    
    # Pos
    x = a * cos_t / denom
    y = a * sin_t * cos_t / denom
    
    # First deriv
    # x' = -a·sin(t)·(1 + 3sin²(t)) / (1 + sin²(t))²
    x_prime = -a * sin_t * (1 + 3 * sin2_t) / denom2
    
    # y' = a·(cos(2t) - sin⁴(t)) / (1 + sin²(t))²
    # cos(2t) = cos²(t) - sin²(t)
    cos_2t = cos2_t - sin2_t
    sin4_t = sin2_t ** 2
    y_prime = a * (cos_2t - sin4_t) / denom2
    
    # Second deriv
    # x'' computation
    sin_3t = 3 * sin_t
    term_x = sin_3t * (1 + 3 * sin2_t)
    d_denom = 2 * sin_t * cos_t
    
    x_double_prime = -a * (
        cos_t * (1 + 3 * sin2_t) / denom2 +
        sin_t * 6 * sin_t * cos_t / denom2 -
        2 * sin_t * (1 + 3 * sin2_t) * d_denom / denom2**2
    ) / denom
    
    # y'' computation
    dt_small = 1e-6
    y_prime_plus = a * (
        (math.cos(2*(t+dt_small)) - math.sin(t+dt_small)**4) / 
        (1 + math.sin(t+dt_small)**2)**2
    )
    y_prime_minus = a * (
        (math.cos(2*(t-dt_small)) - math.sin(t-dt_small)**4) / 
        (1 + math.sin(t-dt_small)**2)**2
    )
    y_double_prime = (y_prime_plus - y_prime_minus) / (2 * dt_small)
    
    return x, y, x_prime, y_prime, x_double_prime, y_double_prime
 
 
def compute_curvature(x_prime, y_prime, x_double_prime, y_double_prime):
    numerator = x_prime * y_double_prime - y_prime * x_double_prime
    speed_squared = x_prime**2 + y_prime**2
    
    if speed_squared < 1e-10:
        return 0.0
    
    denominator = speed_squared ** 1.5
    return numerator / denominator
 
 
def diff_drive_control(curvature, center_speed, wheel_base):
    v_left = center_speed * (1 - (wheel_base / 2) * curvature)
    v_right = center_speed * (1 + (wheel_base / 2) * curvature)
    
    return v_left, v_right
 
 
def motor_speed_conversion(linear_velocity, wheel_radius):
    if abs(linear_velocity) < 1e-6:
        return 0.0
    
    angular_velocity_rad = linear_velocity / wheel_radius
    angular_velocity_deg = angular_velocity_rad * 180 / math.pi
    return angular_velocity_deg
 
 
def drive_lemniscate(a=0.5, speed=0.15, loops=1):

    #print("=" * 60)
    #print("LEMNISCATE TRAJECTORY TRACKING")
    #print("=" * 60)
    #print(f"Parameter a = {a} m")
    #print(f"Desired speed = {speed} m/s")
    #print(f"Loops = {loops} (total parameter range: {loops * 2 * math.pi:.2f} rad)")
    #print(f"Wheel radius = {WHEEL_RADIUS*100:.1f} cm")
    #print(f"Track width = {WHEEL_BASE*100:.1f} cm")
    #print("=" * 60)
    
    t = 0.0
    t_max = loops * 2 * math.pi
    iteration = 0
    
    start_time = time.time()
    
    try:
        while t < t_max:
            x, y, x_p, y_p, x_pp, y_pp = lemniscate_curve(t)
            
            speed_ds_dt = math.sqrt(x_p**2 + y_p**2)
            
            if speed_ds_dt < 1e-8:
                dt_step = 0.01
            else:
                dt_step = SPEED / speed_ds_dt
            
            kappa = compute_curvature(x_p, y_p, x_pp, y_pp)
            
            v_left, v_right = diff_drive_control(kappa, SPEED, WHEEL_BASE)
            
            motor_left = motor_speed_conversion(v_left, WHEEL_RADIUS)
            motor_right = motor_speed_conversion(v_right, WHEEL_RADIUS)
            
            motor_left = max(-500, min(1000, motor_left))
            motor_right = max(-500, min(1000, motor_right))
            
            tank_drive.left_motor.run_forever(speed_sp=int(motor_left))
            tank_drive.right_motor.run_forever(speed_sp=int(motor_right))
            
            # if iteration % 10 == 0:
            #     print(f"t={t:.3f} rad | pos=({x:.4f}, {y:.4f}) | κ={kappa:.4f} | "
            #           f"v_L={v_left:.3f} v_R={v_right:.3f} m/s")
            
            t += dt_step * dt
            iteration += 1
            time.sleep(dt)

    
    # except Exception as e:
    #     print(f"Error: {e}")
    
    finally:
        tank_drive.stop()
        elapsed = time.time() - start_time
 
 
if __name__ == "__main__":
    drive_lemniscate(a=0.1, speed=0.15, loops=1)