#!/usr/bin/python3
# RUN ON BRICK
import socket
import subprocess
import time
from ev3dev2.motor import LargeMotor, OUTPUT_A, OUTPUT_C, SpeedPercent

def parse_neighbours(text):
    """fe80:: addresses from `ip -6 neigh show` output, skipping dead entries."""
    found = []
    for line in text.splitlines():
        parts = line.split()
        if parts and parts[0].lower().startswith("fe80") and "FAILED" not in parts and "INCOMPLETE" not in parts:
            found.append(parts[0].split("%")[0])
    return found


def candidate_interfaces():
    """Every non-loopback interface, USB links first. The brick's USB link has shown up as usb0, usb1 and tether."""
    names = [n for _, n in socket.if_nameindex() if n != "lo"]
    names.sort(key=lambda n: (0 if n.startswith("usb") else 1 if n == "tether" else 2, n))
    return names


def discover_hosts(iface):
    """
    Find the laptop on the USB link without knowing its address: ping the all-nodes multicast
    address so every neighbour answers, then read the neighbour table.
    """
    with open("/dev/null", "w") as devnull:
        for cmd in (["ping6", "-c", "2", "-W", "1", "-I", iface, "ff02::1"],
                    ["ping", "-6", "-c", "2", "-W", "1", "-I", iface, "ff02::1"]):
            try:
                subprocess.call(cmd, stdout=devnull, stderr=devnull)
                break
            except OSError:
                continue
    try:
        out = subprocess.check_output(["ip", "-6", "neigh", "show", "dev", iface], universal_newlines=True)
    except Exception as e:
        print("Neighbour discovery failed on " + iface + ": " + str(e))
        return []
    return parse_neighbours(out)


class Client:
    def __init__(self, host, port):
        print("Setting up client\nAddress: " + host + "\nPort: " + str(port))
        self.s = None
        # Try each USB-related interface until one connects. The configured address goes first,
        # then any laptop found on that link, because link-local addresses differ per computer.
        for iface in candidate_interfaces():
            try:
                scope = socket.if_nametoindex(iface)
            except OSError as e:
                print("No interface " + iface + ": " + str(e))
                continue
            candidates = [host]
            discovered = discover_hosts(iface)
            print("Neighbours discovered on " + iface + ": " + (", ".join(discovered) if discovered else "none"))
            for found in discovered:
                if found not in candidates:
                    candidates.append(found)
            for addr in candidates:
                s = socket.socket(socket.AF_INET6, socket.SOCK_STREAM)
                try:
                    s.settimeout(3)
                    s.connect((addr, port, 0, scope))
                    s.settimeout(None)
                    self.s = s
                    print("Connected to " + addr + " via " + iface)
                    break
                except OSError as e:
                    print("Failed on " + iface + " -> " + addr + ": " + str(e))
                    s.close()
            if self.s is not None:
                break
        if self.s is None:
            raise SystemExit("Could not connect on any interface. Is the laptop script running and port " +
                             str(port) + " allowed through its firewall?")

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


host = "fe80::e47:385d:a1e4:f0d9"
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