#!/usr/bin/env python3
import time
import math
from queue import Queue
from server import Server
from color_tracking import Tracker

# --- INSERT YOUR CALIBRATED HSV VALUES HERE ---
# Update these in your color_tracking.py file or pass them into the tracker
# Example based on color_tracking.py defaults:
# greenLowMask = (58, 65, 45)
# greenHighMask = (76, 149, 124)
# redLowMask = (0, 157, 121)
# redHighMask = (6, 177, 159)

def calculate_joint_movement(point, goal):
    """
    Translates pixel error into joint angle commands.
    A basic Proportional (P) controller based on Image Jacobians.
    """
    px, py = point
    gx, gy = goal
    
    # Calculate error in pixel space
    error_x = gx - px
    error_y = gy - py
    distance = math.hypot(error_x, error_y)
    
    # Stop moving if we are close enough to the target
    if distance < 15.0:
        return 0.0, 0.0
        
    # --- VISUAL SERVOING MATH ---
    # In a full PBVS/IBVS implementation, you would multiply the pixel error by 
    # the inverse Image Jacobian here. For a simple proportional controller:
    Kp = 0.05
    
    # MAPPING: You will need to tune which pixel direction maps to which motor!
    # For example, moving motor 1 might primarily change the X pixel coordinate.
    delta_theta1 = error_x * Kp
    delta_theta2 = error_y * Kp
    
    return delta_theta1, delta_theta2

def main():
    # 1. Setup Server to talk to EV3
    host = "192.168.0.2" #169.254.164.115
    port = 9999
    server = Server(host, port)
    queue = Queue()
    
    # 2. Setup Camera Tracker (Green dot = point, Red dot = goal)
    print("Initializing Camera Tracker...")
    tracker = Tracker('g', 'r')
    time.sleep(2) # Allow camera to warm up
    
    print("Starting Visual Servoing Loop...")
    
    try:
        while True:
            point = tracker.point
            goal = tracker.goal
            
            # Ensure both dots are visible on the camera
            if point != (0,0) and goal != (0,0):
                print(f"Point (Green): {point} | Goal (Red): {goal}")
                
                # Compute required motor movements
                d_theta1, d_theta2 = calculate_joint_movement(point, goal)
                
                if d_theta1 == 0.0 and d_theta2 == 0.0:
                    print("Target reached!")
                    time.sleep(1)
                    continue
                
                # Send the angles to the EV3 
                server.sendAngles(d_theta1, d_theta2, queue)
                
                # Wait for EV3 to reply that the movement is DONE
                reply = queue.get()
                print(f"EV3 Reply: {reply}")
                
            else:
                print("Waiting for both dots to be visible...")
                time.sleep(0.5)
                
    except KeyboardInterrupt:
        print("Shutting down...")
        server.sendTermination()

if __name__ == "__main__":
    main()