#!/usr/bin/python3
# RUN ON BRICK
import socket
import time
from ev3dev2.motor import LargeMotor, OUTPUT_A, OUTPUT_C, SpeedPercent

class Client:
    def __init__(self, host, port):
        print("Setting up client\nAddress: " + host + "\nPort: " + str(port))
        self.s = None
        # Try each USB-related interface until one connects
        for iface in ("tether", "usb0"):
            try:
                s = socket.socket(socket.AF_INET6, socket.SOCK_STREAM)
                s.settimeout(5)
                s.connect((host, port, 0, socket.if_nametoindex(iface)))
                s.settimeout(None)
                self.s = s
                print("Connected via " + iface)
                break
            except OSError as e:
                print("Failed on " + iface + ": " + str(e))
                s.close()
        if self.s is None:
            raise SystemExit("Could not connect on any interface")

        self.motor_base = LargeMotor(OUTPUT_A)
        self.motor_joint = LargeMotor(OUTPUT_C)

    def pollData(self):
        print("Waiting for Data")
        data = self.s.recv(128).decode("UTF-8")
        print("Data Received: " + data)
        return data

    def sendDone(self):
        self.s.send("DONE".encode("UTF-8"))

    def sendReset(self):
        self.s.send("RESET".encode("UTF-8"))

    def moveMotors(self, d_theta1, d_theta2):
       
        self.motor_base.on_for_degrees(SpeedPercent(20), d_theta1, block=False)
       
        self.motor_joint.on_for_degrees(SpeedPercent(20), d_theta2, block=False)


        self.motor_base.wait_until_not_moving()
        self.motor_joint.wait_until_not_moving()


host = "fe80::f6c9:a267:9ef2:9e9b"
port = 9999
client = Client(host, port)


while True:
    data = client.pollData()

    if data == "EXIT":
        print("Received EXIT signal. Stopping client.")
        break

    try:
        # Parse "d_theta1,d_theta2" string from server
        angles = data.split(",")
        d_theta1 = float(angles[0])
        d_theta2 = float(angles[1])

        # Execute motor rotation
        client.moveMotors(d_theta1, d_theta2)

        # Notify server that motor movement finished
        client.sendDone()

    except Exception as e:
        print("Error processing movement command:", e)
        client.sendDone()