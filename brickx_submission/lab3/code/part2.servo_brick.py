#!/usr/bin/env python3
from ev3dev2.motor import LargeMotor, OUTPUT_A, OUTPUT_C
import time
from client import Client

# Initialize Motors
m1 = LargeMotor(OUTPUT_A)
m2 = LargeMotor(OUTPUT_C)
SPEED = 15

def move_joints(delta_theta1, delta_theta2):
    """Moves the motors by the specified relative angles."""
    # EV3 motors use degrees, so ensure the server is sending degrees
    m1.on_for_degrees(SPEED, delta_theta1, block=False)
    m2.on_for_degrees(SPEED, delta_theta2, block=True)

def main():
    host = "192.168.0.2" # Update to the Laptop's IP address (USB ethernet adapter)
    port = 9999
    
    # Connect to the laptop server
    ev3_client = Client(host, port)
    
    print("Client running, waiting for vision commands...")
    
    while True:
        # Block until data is received from the laptop server
        data = ev3_client.pollData()
        
        if data == "EXIT":
            print("Termination received. Exiting.")
            break
            
        try:
            # Parse the format "angle1,angle2" sent by the server
            angles = data.split(',')
            if len(angles) == 2:
                d_t1 = float(angles[0])
                d_t2 = float(angles[1])
                
                print(f"Moving base by {d_t1} deg, joint by {d_t2} deg")
                move_joints(d_t1, d_t2)
                
                # Let the laptop know the move is finished so it can take a new picture
                ev3_client.sendDone()
        except Exception as e:
            print(f"Error parsing data: {e}")
            ev3_client.sendReset()

if __name__ == "__main__":
    main()