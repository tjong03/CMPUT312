#!/usr/bin/env python3
import time
import numpy as np
from queue import Queue
from server import Server
from color_tracking import Tracker

def estimate_jacobian(tracker, server, queue, delta_theta=5.0):
    """
    Estimates the initial Image Jacobian by applying small finite differences.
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
        # Part 2.1: Initial Jacobian
        J = estimate_jacobian(tracker, server, queue, delta_theta=5.0)
        
        print("\nStarting Visual Servoing Loop...")
        Kp = 0.1             # Proportional gain for movement speed
        alpha = 0.5          # Controls magnitude of the Broyden update
        error_threshold = 15.0 # Stopping criterion threshold in pixels
        
        while True:
            point = tracker.point
            goal = tracker.goal
            
            if point != (0,0) and goal != (0,0):
                # Reshape coordinates into 2x1 column vectors for matrix math
                p_curr = np.array(point, dtype=float).reshape(2, 1)
                g_curr = np.array(goal, dtype=float).reshape(2, 1)
                
                # Calculate image-space error
                error = g_curr - p_curr
                
                # --- Part 2.2: Define a stopping criterion ---
                distance = np.linalg.norm(error)
                print(f"Distance to target: {distance:.2f} px")
                
                if distance < error_threshold:
                    print(f"Target reached! Error is below {error_threshold} px.")
                    break
                
                # Compute required joint angles using current Jacobian
                J_inv = np.linalg.pinv(J)
                dq = Kp * np.dot(J_inv, error) # This is delta_q_k (2x1 vector)
                
                d_theta1 = float(dq[0, 0])
                d_theta2 = float(dq[1, 0])
                
                print(f"Moving -> Base: {d_theta1:.2f}°, Joint: {d_theta2:.2f}°")
                server.sendAngles(d_theta1, d_theta2, queue)
                queue.get() # Wait for 'DONE' from EV3
                
                time.sleep(0.5) # Allow camera frame to stabilize
                
                # --- Part 2.3: Implement the Broyden update ---
                new_point = tracker.point
                p_next = np.array(new_point, dtype=float).reshape(2, 1)
                
                # Calculate observed image-space displacement (delta_y_k)
                dy = p_next - p_curr 
                
                # Calculate denominator: dq_k^T * dq_k
                dq_T_dq = np.dot(dq.T, dq)[0, 0]
                
                # Update J if the movement was significant enough to avoid division by zero
                if dq_T_dq > 1e-6:
                    # Numerator term 1: (delta_y_k - J_k * delta_q_k)
                    term1 = dy - np.dot(J, dq)
                    # Full Broyden numerator: term1 * delta_q_k^T
                    numerator = np.dot(term1, dq.T)
                    
                    # Update Jacobian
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