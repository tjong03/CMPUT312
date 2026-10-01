
#!/usr/bin/env python3
import math
from time import sleep
from ev3dev2.motor import LargeMotor, OUTPUT_A, OUTPUT_B, SpeedPercent, MoveTank, Motor
from ev3dev2.sensor import INPUT_1, INPUT_2, INPUT_3 
from ev3dev2.sensor.lego import TouchSensor, ColorSensor
from ev3dev2.led import Leds
from ev3dev2.display import Display
import csv
import time
from ev3dev2.motor import LargeMotor, OUTPUT_B, OUTPUT_A, OUTPUT_C
from ev3dev2.sensor.lego import TouchSensor


ts = TouchSensor(INPUT_1)

m1 = LargeMotor(OUTPUT_A)
m2 = LargeMotor(OUTPUT_C)
L2 = 10.8
L1 = 10
speed = 5
def caculatex(angle1, angle2, l):
    return l*math.cos(angle1 + angle2) 

def caculatey(angle1, angle2, l):
    return l*math.sin(angle1 + angle2)
def caculate_angle(position, count_per_rot):
    return position * (360/count_per_rot)


def main(point1, point2, point3):
    (x1,y1) = point1
    (x2, y2) = point2
    (x3,y3) = point3
    # Intersection
    D1 = ((x1**2) + (y1**2) - L1**2 - L2 **2)/ (2*L1*L2)
    theta12 = math.acos(D1)
    theta11 = math.atan(y1/x1) - math.atan(L2*math.sin(theta12)/(L1 +L2 *math.cos(theta12)))
    m1.on_for_degrees(speed=speed, degrees=math.degrees(theta11))
    m2.on_for_degrees(speed=speed, degrees=math.degrees(theta12))
    final_x1 = 0
    final_y1 = 0

    while True:
        if ts.is_pressed:
            final_angle_1= math.radians(caculate_angle(m1.position,m1.count_per_rot))
            final_angle_2 = math.radians(caculate_angle(m2.position,m2.count_per_rot))
            final_x1 = caculatex(final_angle_1, 0)+caculatex(final_angle_1, final_angle_2)
            final_y1 = caculatey(final_angle_1, 0)+caculatey(final_angle_1, final_angle_2)
            print(f"(x,y) for p1= ({final_x1} {final_y1}")
            break
    # Line one
    D2 = ((x2**2) + (y2**2) - L1**2 - L2 **2)/ (2*L1*L2)
    theta22 = math.acos(D2)
    theta21 = math.atan(y2/x2) - math.atan(L2*math.sin(theta12)/(L1 +L2 *math.cos(theta22)))
    m1.on_for_degrees(speed=speed, degrees=math.degrees(theta21))
    m2.on_for_degrees(speed=speed, degrees=math.degrees(theta22))
    final_x2 = 0
    final_y2 = 0
    
    m1.on_for_degrees(speed=speed, degrees=math.degrees(theta11 - theta21))
    m2.on_for_degrees(speed=speed, degrees=math.degrees(theta12 - theta22))     

    D3 = ((x3**2) + (y3**2) - L1**2 - L2 **2)/ (2*L1*L2)
    theta32 = math.acos(D3)
    theta31 = math.atan(y3/x3) - math.atan(L2*math.sin(theta32)/(L1 +L2 *math.cos(theta32)))
    m1.on_for_degrees(speed=speed, degrees=math.degrees(theta31))
    m2.on_for_degrees(speed=speed, degrees=math.degrees(theta32))
    final_x3 = 0
    final_y3 = 0
    while True:
        if ts.is_pressed:
            final_angle_1= math.radians(caculate_angle(m1.position,m1.count_per_rot))
            final_angle_2 = math.radians(caculate_angle(m2.position,m2.count_per_rot))
            final_x3 = caculatex(final_angle_1, 0)+caculatex(final_angle_1, final_angle_2)
            final_y3 = caculatey(final_angle_1, 0)+caculatey(final_angle_1, final_angle_2)
            print(f"(x,y) for p2 = ({final_x3} {final_y3}")
            break
    v1 = (final_x2 - final_x1, final_y2 - final_y1)
    v2 = (final_x3 - final_x1, final_y3 - final_y1)
    dot = v1[0] * v2[0] + v1[1] * v2[1]


    mag1 = math.sqrt(v1[0]**2 + v1[1]**2)
    mag2 = math.sqrt(v2[0]**2 + v2[1]**2)

    angle = math.acos(dot / (mag1 * mag2))
    print(f" Final angle: {angle}")
    # Line 2





    

if __name__ == "__main__":
    main(90,0)

    