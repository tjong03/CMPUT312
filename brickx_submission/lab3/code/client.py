#!/usr/bin/python3
# RUN ON BRICK
import socket
import subprocess
import time
from ev3dev2.motor import LargeMotor, OUTPUT_A, OUTPUT_C, SpeedPercent, SpeedDPS

MAX_DPS    = 90.0   # hard cap on commanded joint speed (deg/s), whatever the laptop asks for
WATCHDOG_S = 0.8    # if no command arrives for this long while moving, stop the motors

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
                    s.settimeout(WATCHDOG_S)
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
        self.moving = False

    def pollData(self):
        """Next command, "" if the laptop closed the link, or None if nothing arrived for WATCHDOG_S seconds."""
        try:
            data = self.s.recv(128).decode("UTF-8")
        except socket.timeout:
            return None
        if not data.startswith("V,"):          # speed commands arrive ~10x/s: don't flood the log
            print("Data Received: " + data)
        return data

    def sendDone(self):
        self.s.send("DONE".encode("UTF-8"))

    def sendReset(self):
        self.s.send("RESET".encode("UTF-8"))

    def setSpeeds(self, w1, w2):
        """Run both joints continuously at w1, w2 deg/s (0 = stop and hold position)."""
        for motor, w in ((self.motor_base, w1), (self.motor_joint, w2)):
            w = max(-MAX_DPS, min(MAX_DPS, w))
            if abs(w) < 0.5:
                motor.off(brake=True)
            else:
                motor.on(SpeedDPS(w), brake=True, block=False)
        self.moving = abs(w1) >= 0.5 or abs(w2) >= 0.5

    def stopMotors(self):
        self.motor_base.off(brake=True)
        self.motor_joint.off(brake=True)
        self.moving = False

    def sendPositions(self):
        self.s.send("P,{:.2f},{:.2f}".format(self.motor_base.position, self.motor_joint.position).encode("UTF-8"))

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

    if data is None:                       # laptop went quiet: don't leave the arm running
        if client.moving:
            print("No command for {} s - stopping motors".format(WATCHDOG_S))
            client.stopMotors()
        continue

    if data == "" or data == "EXIT":       # "" = connection closed
        print("Received EXIT signal. Stopping client.")
        client.stopMotors()
        break

    try:
        if data.startswith("V,"):
            # Speed command "V,w1,w2" (deg/s): keep running at these speeds, reply with motor positions
            _, w1, w2 = data.split(",")
            client.setSpeeds(float(w1), float(w2))
            client.sendPositions()
            continue

        # Relative move "d_theta1,d_theta2" (degrees): used for the Jacobian probes
        angles = data.split(",")
        d_theta1 = float(angles[0])
        d_theta2 = float(angles[1])

        # Execute motor rotation
        client.moveMotors(d_theta1, d_theta2)

        # Notify server that motor movement finished
        client.sendDone()

    except Exception as e:
        print("Error processing movement command:", e)
        client.stopMotors()
        client.sendDone()