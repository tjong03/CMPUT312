#!/usr/bin/env python3
import time
import numpy as np
from queue import Queue
from server import Server
from color_tracking import Tracker

def estimate_jacobian(tracker, server, queue, delta_theta=5.0):
    """
    Part 2.1: Estimates the initial Image Jacobian by applying small finite differences.
    """
    print("Estimating initial Image Jacobian...")
    while tracker.point == (0, 0):
        time.sleep(0.5)
    
    u0, v0 = tracker.point

    # Step 1: Perturb Joint 1
    server.sendAngles(delta_theta, 0.0, queue)
    queue.get()
    time.sleep(1.0)
    u1, v1 = tracker.point
    J_00 = (u1 - u0) / delta_theta
    J_10 = (v1 - v0) / delta_theta
    server.sendAngles(-delta_theta, 0.0, queue)
    queue.get()
    time.sleep(1.0)

    # Step 2: Perturb Joint 2
    server.sendAngles(0.0, delta_theta, queue)
    queue.get()
    time.sleep(1.0)
    u2, v2 = tracker.point
    J_01 = (u2 - u0) / delta_theta
    J_11 = (v2 - v0) / delta_theta
    server.sendAngles(0.0, -delta_theta, queue)
    queue.get()
    time.sleep(1.0)

    J = np.array([
        [J_00, J_01],
        [J_10, J_11]
    ])
    return J

def main():
    host = "192.168.0.2"
    port = 9999
    server = Server(host, port)
    queue = Queue()
    
    print("Initializing Camera Tracker...")
    tracker = Tracker('g', 'r')
    time.sleep(2) 
    
    try:
        J = estimate_jacobian(tracker, server, queue, delta_theta=5.0)
        
        print("\nStarting Continuous Visual Servoing Loop...")
        Kp = 0.15            # Proportional gain
        alpha = 0.5          # Controls magnitude of the Broyden update
        error_threshold = 15.0 # Threshold to pause movement in pixels
        
        while True:
            point = tracker.point
            goal = tracker.goal
            
            if point != (0,0) and goal != (0,0):
                p_curr = np.array(point, dtype=float).reshape(2, 1)
                g_curr = np.array(goal, dtype=float).reshape(2, 1)
                
                # Calculate image-space error
                error = g_curr - p_curr
                distance = np.linalg.norm(error)
                
                # --- Part 2.6: Moving target tracking ---
                if distance < error_threshold:
                    print(f"Target reached (Error: {distance:.2f} px). Tracking...")
                    time.sleep(0.5)
                    # Loop continues checking camera instead of breaking
                    continue 
                
                # Part 2.4: Calculate the motion update
                J_inv = np.linalg.pinv(J)
                dq = Kp * np.dot(J_inv, error) 
                
                d_theta1 = float(dq[0, 0])
                d_theta2 = float(dq[1, 0])
                
                # Part 2.5: Update the motor joint angles
                print(f"Tracking Target -> Base: {d_theta1:.2f}°, Joint: {d_theta2:.2f}°")
                server.sendAngles(d_theta1, d_theta2, queue)
                queue.get() 
                
                time.sleep(0.1) # Shorter sleep for faster tracking updates
                
                # Part 2.3: Implement the Broyden update
                new_point = tracker.point
                p_next = np.array(new_point, dtype=float).reshape(2, 1)
                
                dy = p_next - p_curr 
                dq_T_dq = np.dot(dq.T, dq)[0, 0]
                
                if dq_T_dq > 1e-6:
                    term1 = dy - np.dot(J, dq)
                    numerator = np.dot(term1, dq.T)
                    J = J + alpha * (numerator / dq_T_dq)
                    
            else:
                print("Waiting for both dots to be visible...")
                time.sleep(0.5)
                
    except KeyboardInterrupt:
        print("Shutting down...")
    finally:
        server.sendTermination()

if __name__ == "__main__":
    main()