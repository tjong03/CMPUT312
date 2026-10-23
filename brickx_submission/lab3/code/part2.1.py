#!/usr/bin/env python3
import time
import numpy as np
from queue import Queue
from server import Server
from color_tracking import Tracker

def estimate_jacobian(tracker, server, queue, delta_theta=5.0):
    """
    Estimates the Image Jacobian by applying small finite differences 
    to each joint independently and measuring the pixel response.
    """
    print("Estimating initial Image Jacobian...")

    # Wait for the end-effector (green dot) to be visible
    while tracker.point == (0, 0):
        print("Waiting for end-effector to be visible...")
        time.sleep(0.5)
    
    # Record the baseline pixel coordinate (u, v)
    u0, v0 = tracker.point
    print(f"Baseline pixel position: ({u0}, {v0})")

    # --- Step 1: Perturb Joint 1 ---
    print(f"Moving Joint 1 by {delta_theta} degrees...")
    server.sendAngles(delta_theta, 0.0, queue)
    queue.get()       # Block until EV3 replies 'DONE'
    time.sleep(1.0)   # Wait for camera frame to stabilize
    
    u1, v1 = tracker.point
    print(f"New position after Joint 1 movement: ({u1}, {v1})")
    
    # Calculate Column 1 of the Jacobian
    J_00 = (u1 - u0) / delta_theta  # du/dθ1
    J_10 = (v1 - v0) / delta_theta  # dv/dθ1

    # Return Joint 1 to baseline to avoid compounding errors
    print("Returning Joint 1 to baseline...")
    server.sendAngles(-delta_theta, 0.0, queue)
    queue.get()
    time.sleep(1.0)

    # --- Step 2: Perturb Joint 2 ---
    print(f"Moving Joint 2 by {delta_theta} degrees...")
    server.sendAngles(0.0, delta_theta, queue)
    queue.get()
    time.sleep(1.0)
    
    u2, v2 = tracker.point
    print(f"New position after Joint 2 movement: ({u2}, {v2})")
    
    # Calculate Column 2 of the Jacobian
    J_01 = (u2 - u0) / delta_theta  # du/dθ2
    J_11 = (v2 - v0) / delta_theta  # dv/dθ2

    # Return Joint 2 to baseline
    print("Returning Joint 2 to baseline...")
    server.sendAngles(0.0, -delta_theta, queue)
    queue.get()
    time.sleep(1.0)

    # --- Step 3: Assemble Matrix ---
    J = np.array([
        [J_00, J_01],
        [J_10, J_11]
    ])
    
    print("\n--- Estimated Image Jacobian ---")
    print(J)
    print("--------------------------------\n")
    return J

def main():
    host = "192.168.0.2" # Update if needed
    port = 9999
    server = Server(host, port)
    queue = Queue()
    
    print("Initializing Camera Tracker...")
    tracker = Tracker('g', 'r')
    time.sleep(2) 
    
    try:
        # Part 2.1: Estimate the initial Jacobian
        J = estimate_jacobian(tracker, server, queue, delta_theta=5.0)
        
        # Calculate the pseudo-inverse to test conditioning
        J_inv = np.linalg.pinv(J)
        
        print("\n--- Pseudo-Inverse of Jacobian ---")
        print(J_inv)
        print("----------------------------------\n")
        print("Part 2.1 Calibration complete.")
        
    except KeyboardInterrupt:
        print("Shutting down...")
    finally:
        server.sendTermination()

if __name__ == "__main__":
    main()
