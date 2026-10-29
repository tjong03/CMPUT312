#################################################################################################################################
### This file implements color specific sphere tracking. It can potentially be used for tracking recovery by object detection ###
#################################################################################################################################

# Changes vs. the original (all aimed at making the servo loop's measurements trustworthy):
#   1. Every detection is timestamped and kept in a short history.
#   2. measure() returns the median of the newest detections taken AFTER a given time, so the
#      controller can wait out camera latency instead of reading a stale position.
#   3. Camera buffer set to 1 frame (less queued, outdated video) and a failed read ends the thread cleanly.
#   4. Gaussian blue values set to 5 since smaller stickers are blurred out. 

import cv2
import numpy as np
import threading
import time
import collections

#####HSV Colour Ranges#################
#If the ball is red (0-10) or (170-180)
redLowMask = (150, 69, 0)
redHighMask = (180, 255, 255)

#If the ball is blue
blueLowMask = (100, 150, 0)
blueHighMask = (140, 255, 255)

#If the ball is orange
orangeLowMask = (5, 110, 170)
orangeHighMask = (50, 255, 255)

#If the ball is green
greenLowMask= (35, 135, 0)
greenHighMask= (80, 255, 255)
########################################

class Tracker:

    def __init__(self, pointColor, goalColor):
        self.point = (0, 0)
        self.goal = (0, 0)
        self.lock = threading.Lock()
        self.masks = {}   # latest binary mask per colour, for the debug window
        # (timestamp, u, v) for every successful detection, newest last
        self.hist = {'point': collections.deque(maxlen=60),
                     'goal': collections.deque(maxlen=60)}
        thread = threading.Thread(target=self.TrackerThread, args=(pointColor, goalColor), daemon=True)
        thread.start()

    def measure(self, which, since, n=5, timeout=3.0):
        """
        Median (u, v) of the newest n detections of 'point' or 'goal' that were
        processed after time `since`. Returns None if n fresh detections do not
        arrive within `timeout` seconds (target lost / not visible).
        """
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self.lock:
                fresh = [(u, v) for (t, u, v) in self.hist[which] if t > since]
            if len(fresh) >= n:
                fresh = fresh[-n:]
                us = sorted(p[0] for p in fresh)
                vs = sorted(p[1] for p in fresh)
                return (us[n // 2], vs[n // 2])
            time.sleep(0.01)
        return None

    def TrackerThread(self, pointColor, goalColor):
        print("Tracker Started")
        # Get the camera
        vc = cv2.VideoCapture(1) # regular camera
        # if using firewire, 
        # vc = cv2.VideoCapture(0, cv2.CAP_DC1394)
        vc.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # don't let old frames queue up 
        if vc.isOpened(): # try to get the first frame
            rval, frame = vc.read()
        else:
            rval = False
        while rval:
            # Handle current frame
            rval, frame = vc.read()
            if not rval:
                break
            circlesPoint = self.GetLocation(frame, pointColor)
            circlesGoal = self.GetLocation(frame, goalColor)
            self.DrawCircles(frame, circlesPoint, (255, 0, 0))
            self.DrawCircles(frame, circlesGoal, (0, 0, 255))

            now = time.time()
            if circlesPoint is not None:
                u, v = float(circlesPoint[0][0][0]), float(circlesPoint[0][0][1])
                self.point = (u, v)
                with self.lock:
                    self.hist['point'].append((now, u, v))
            if circlesGoal is not None:
                u, v = float(circlesGoal[0][0][0]), float(circlesGoal[0][0][1])
                self.goal = (u, v)
                with self.lock:
                    self.hist['goal'].append((now, u, v))

            # Shows the original image with the detected circles drawn, plus the masks.
            cv2.imshow("Result", frame)
            self.ShowMasks(pointColor, goalColor, circlesPoint is not None, circlesGoal is not None)

            # check if esc key pressed
            key = cv2.waitKey(20)
            if key == 27:
                break
        
        vc.release()
        cv2.destroyAllWindows()
        print("Tracker Ended")

    def GetLocation(self, frame, color):
        # Gaussian blur BEFORE the HSV conversion, same as the HSV tuner, so tuned ranges transfer directly
        blurred = cv2.GaussianBlur(frame, (5, 5), 0)
        hsv = cv2.cvtColor(blurred, cv2.COLOR_BGR2HSV)
        lo, hi = {'r': (redLowMask, redHighMask), 'o': (orangeLowMask, orangeHighMask),
                  'b': (blueLowMask, blueHighMask), 'g': (greenLowMask, greenHighMask)}[color]
        mask = cv2.inRange(hsv, lo, hi)
        # Perform erosion and dilation in the image (in 11x11 pixels squares) in order to reduce the "blips" on the mask
        mask = cv2.erode(mask, np.ones((11, 11), np.uint8), iterations=2)
        mask = cv2.dilate(mask, np.ones((11, 11), np.uint8), iterations=5)
        self.masks[color] = mask                      # shown in the "Masks" window
        # Mask the blurred image so that we only consider the areas with the desired colour
        masked_blurred = cv2.bitwise_and(blurred, blurred, mask=mask)
        # Convert the masked image to gray scale (Required by HoughCircles routine)
        result = cv2.cvtColor(masked_blurred, cv2.COLOR_BGR2GRAY)
        # Detect circles in the image using Canny edge and Hough transform
        circles = cv2.HoughCircles(result, cv2.HOUGH_GRADIENT, 1.5, 300, param1=100, param2=20, minRadius=20, maxRadius=200)
        return circles

    def ShowMasks(self, pointColor, goalColor, foundPoint, foundGoal):
        """Side-by-side debug view of the two masks (white = pixels inside the HSV range)."""
        panels = []
        for color, label, found in ((pointColor, "end effector", foundPoint), (goalColor, "target", foundGoal)):
            m = self.masks.get(color)
            if m is None:
                return
            p = cv2.cvtColor(m, cv2.COLOR_GRAY2BGR)
            txt = "{} ('{}'): {}  ({} px)".format(label, color, "FOUND" if found else "LOST", int(cv2.countNonZero(m)))
            cv2.putText(p, txt, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                        (0, 255, 0) if found else (0, 0, 255), 2)
            panels.append(p)
        cv2.imshow("Masks", np.hstack(panels))

    def DrawCircles(self, frame, circles, dotColor):
        # ensure at least some circles were found
        if circles is not None:
            # convert the (x, y) coordinates and radius of the circles to integers
            circles = np.round(circles[0, :]).astype("int")
            # loop over the (x, y) coordinates and radius of the circles
            for (x, y, r) in circles:
                #print("Circle: " + "("+str(x)+","+str(y)+")")
                # draw the circle in the output image, then draw a rectangle corresponding to the center of the circle
                # The circles and rectangles are drawn on the original image.
                cv2.circle(frame, (x, y), r, (0, 255, 0), 4)
                cv2.rectangle(frame, (x - 5, y - 5), (x + 5, y + 5), dotColor, -1)