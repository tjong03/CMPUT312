# Shared pieces for part2_trial.py and part2_track.py (laptop, Python 3.6, pure-python 2x2 linear algebra).
#
# Motion model: CONTINUOUS VELOCITY CONTROL. The brick keeps the motors running at the joint speeds we send
# (deg/s) and we update them ~10x per second from the latest image error:
#       qdot = GAIN * J+ * e          (e = goal - end effector, in pixels)
# so the arm slows down smoothly as the error shrinks. Commanded speed is capped (MAX_SPEED) and its change per
# second is limited (MAX_ACCEL), so there are no jerky start/stop steps.
import collections
import math
import time
from queue import Queue
from server import Server
from color_tracking2 import Tracker

# Sticker colours: letters understood by color_tracking.Tracker ('r' red, 'o' orange, 'g' green, 'b' blue)
EE_COLOR   = 'g'   # end effector
GOAL_COLOR = 'o'   # target

# ------------------------------------------------------------------
# Tunables
# ------------------------------------------------------------------
CAM_LATENCY = 0.30   # s: after the arm stops, wait this long before trusting the image (safe upper bound)
CAM_DELAY   = 0.20   # s: default camera+processing delay; estimate_jacobian() measures the real one
OBS_TIMEOUT = 1.5    # s: how long to wait for fresh detections before calling a dot "not visible"

GAIN      = 1.5      # 1/s: error time-constant ~ 1/GAIN. Keep GAIN * (total loop delay) well under 1.
MAX_SPEED = 30.0     # deg/s: cap on the LARGER joint speed (direction is preserved)
MIN_SPEED = 4.0      # deg/s: below this the motors stall on friction, so near the goal we keep at least this
MAX_ACCEL = 60.0     # deg/s^2: limit on how fast the commanded speed may change (smooth start and stop)
CTRL_DT   = 0.10     # s between speed commands

STOP_PX = 10.0       # image error (px) below which the target counts as "reached"
HYST    = 1.5        # once reached, don't move again until error exceeds HYST * STOP_PX

ALPHA       = 0.3    # Broyden update strength (0 = frozen Jacobian, 1 = full secant update)
DAMPING     = 0.05   # damped-least-squares damping, relative to J's typical singular value
MIN_DQ      = 1.0    # deg: Broyden ignores steps smaller than this (image motion is buried in noise)
LEARN_DQ    = 2.0    # deg: the arm must have moved this far since the last update before we learn again
DELTA_THETA = 8.0    # deg: probe size for the initial Jacobian

# ------------------------------------------------------------------
# Small linear-algebra helpers
# ------------------------------------------------------------------

def matrix_transpose(A):
    return [list(row) for row in zip(*A)]


def matrix_multiply(A, B):
    rows_A = len(A)
    cols_A = len(A[0])
    cols_B = len(B[0])
    result = [[0.0 for _ in range(cols_B)] for _ in range(rows_A)]
    for i in range(rows_A):
        for j in range(cols_B):
            for k in range(cols_A):
                result[i][j] += A[i][k] * B[k][j]
    return result


def matrix_add(A, B):
    return [[A[i][j] + B[i][j] for j in range(len(A[0]))] for i in range(len(A))]


def matrix_subtract(A, B):
    return [[A[i][j] - B[i][j] for j in range(len(A[0]))] for i in range(len(A))]


def scalar_multiply(scalar, A):
    return [[scalar * A[i][j] for j in range(len(A[0]))] for i in range(len(A))]


def vector_norm(v):
    return math.sqrt(sum(x * x for row in v for x in row))


def matrix_inverse_2x2(A):
    a, b = A[0]
    c, d = A[1]
    det = a * d - b * c
    if abs(det) < 1e-12:
        return None
    return [[d / det, -b / det], [-c / det, a / det]]


def damped_pinv(J, rel_damping=DAMPING):
    """
    Damped least-squares inverse:  J^T (J J^T + lambda^2 I)^-1
    Equals J^-1 when J is well conditioned, but its gain stays bounded as J becomes
    singular (arm nearly stretched out / folded, or a bad Broyden update), where a plain
    inverse would command huge joint speeds. lambda is scaled to J's own size because
    J is in px/deg and its magnitude depends on the camera placement.
    """
    JT = matrix_transpose(J)
    JJT = matrix_multiply(J, JT)
    sigma = math.sqrt((JJT[0][0] + JJT[1][1]) / 2.0)   # typical singular value of J
    lam2 = (rel_damping * sigma) ** 2
    JJT[0][0] += lam2
    JJT[1][1] += lam2
    inv = matrix_inverse_2x2(JJT)
    if inv is None:
        return None
    return matrix_multiply(JT, inv)


def broyden_update(J, dq, dy, alpha=ALPHA):
    """Part 2.3:  J <- J + alpha * (dy - J dq) dq^T / (dq^T dq)"""
    dq_T = matrix_transpose(dq)
    dq_T_dq = matrix_multiply(dq_T, dq)[0][0]
    if dq_T_dq < MIN_DQ ** 2:
        return J
    resid = matrix_subtract(dy, matrix_multiply(J, dq))
    return matrix_add(J, scalar_multiply(alpha / dq_T_dq, matrix_multiply(resid, dq_T)))


# ------------------------------------------------------------------
# Brick link
# ------------------------------------------------------------------

class Arm:
    """
    Talks to client.py on the brick.
      move(d1, d2)   blocking relative move in degrees (used for the Jacobian probes)
      drive(w1, w2)  set joint speeds in deg/s; the brick keeps running at them and replies with its motor
                     positions, which we log with a timestamp so images can be matched to joint angles.
    """
    def __init__(self, server, queue):
        self.server = server
        self.queue = queue
        self.hist = collections.deque(maxlen=600)    # (time, q1, q2) from the brick's replies

    def move(self, d1, d2):
        """Send a relative joint move, block until the brick says DONE, return the time it finished."""
        self.server.sendAngles(d1, d2, self.queue)
        self.queue.get()
        return time.time()

    def drive(self, w1, w2):
        t0 = time.time()
        self.server.cs.send("V,{:.3f},{:.3f}".format(w1, w2).encode("UTF-8"))
        reply = self.server.cs.recv(128).decode("UTF-8")
        t1 = time.time()
        parts = reply.strip().split(",")
        if len(parts) != 3 or parts[0] != "P":
            raise RuntimeError("Unexpected reply {!r} to a speed command. Is the NEW client.py running on the brick?".format(reply))
        q = (float(parts[1]), float(parts[2]))
        self.hist.append(((t0 + t1) / 2.0, q[0], q[1]))
        return q

    def q_at(self, t):
        """Joint angles (motor degrees) at time t, interpolated from the brick's position reports."""
        h = self.hist
        if not h:
            return None
        if t <= h[0][0]:
            return (h[0][1], h[0][2])
        if t >= h[-1][0]:
            return (h[-1][1], h[-1][2])
        for i in range(len(h) - 1, 0, -1):
            if h[i - 1][0] <= t <= h[i][0]:
                t0, a0, b0 = h[i - 1]
                t1, a1, b1 = h[i]
                f = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
                return (a0 + f * (a1 - a0), b0 + f * (b1 - b0))
        return (h[-1][1], h[-1][2])

    def close(self):
        try:
            self.drive(0.0, 0.0)
        except Exception:
            pass
        try:
            self.server.sendTermination()
        except Exception:
            pass


def connect(port=9999):
    """Start the camera tracker, wait for the EV3 client, return (tracker, arm)."""
    print("Initializing Camera Tracker...")
    tracker = Tracker(EE_COLOR, GOAL_COLOR)
    time.sleep(2)
    print("Waiting for EV3 client to connect on port", port)
    server = Server("::", port)   # '::' accepts IPv6 connections from USB tethering (fe80::...)
    return tracker, Arm(server, Queue())


# ------------------------------------------------------------------
# Camera helpers
# ------------------------------------------------------------------

def latest(tracker, which, n=3, max_age=0.8, since=0.0):
    """
    Median position of the n newest detections of 'point' or 'goal' (none older than max_age s, all after
    `since`) and their mean timestamp: ((u, v), t). None if the dot is not currently visible.
    """
    now = time.time()
    with tracker.lock:
        recent = [(t, u, v) for (t, u, v) in tracker.hist[which] if now - t <= max_age and t > since][-n:]
    if len(recent) < n:
        return None
    us = sorted(r[1] for r in recent)
    vs = sorted(r[2] for r in recent)
    return (us[n // 2], vs[n // 2]), sum(r[0] for r in recent) / float(n)


def acquire_point(tracker, since=None, timeout=None):
    """Fresh end-effector position. Keeps looking until visible (timeout=None) or returns None after `timeout` s."""
    t0 = time.time()
    if since is None:
        since = t0
    while True:
        p = tracker.measure('point', since, timeout=OBS_TIMEOUT)
        if p is not None:
            return p
        if timeout is not None and time.time() - t0 >= timeout:
            return None
        print("End-effector dot not visible - holding still until it is...")
        since = time.time()


def acquire_goal(tracker):
    """Block until the target dot is seen; returns its position."""
    while True:
        g = tracker.measure('goal', time.time(), n=3, timeout=OBS_TIMEOUT)
        if g is not None:
            return g
        print("Target dot not visible - place the target in view...")


# ------------------------------------------------------------------
# Part 2.1: initial Jacobian (+ camera delay)
# ------------------------------------------------------------------

def first_change(tracker, p0, since, thresh=6.0):
    """Time of the first detection after `since` that is > thresh px from p0 (two in a row), else None."""
    with tracker.lock:
        pts = [(t, u, v) for (t, u, v) in tracker.hist['point'] if t > since]
    for a, b in zip(pts, pts[1:]):
        if (math.hypot(a[1] - p0[0], a[2] - p0[1]) > thresh and
                math.hypot(b[1] - p0[0], b[2] - p0[1]) > thresh):
            return a[0]
    return None


def estimate_jacobian(tracker, arm, delta=DELTA_THETA):
    """
    Columns of J are the image-plane velocity of the end effector per degree of each motor:
        J = [[du/dtheta1, du/dtheta2],
             [dv/dtheta1, dv/dtheta2]]      (px / deg)
    Each joint is probed alone with a finite difference; the baseline is re-measured after
    each probe returns so gear backlash doesn't leak into the next column.
    The same probes also time how long the camera takes to show the motion (the loop's delay).
    Returns (J, camera_delay_s). If the dot is hidden at any point the arm waits (it never raises).
    """
    print("Estimating initial Image Jacobian...")
    p0 = acquire_point(tracker)
    cols, delays = [], []
    for axis in (0, 1):
        d = [0.0, 0.0]
        d[axis] = delta
        t_cmd = time.time()
        t = arm.move(d[0], d[1])
        tc = first_change(tracker, p0, t_cmd)
        if tc is not None:
            delays.append(tc - t_cmd - 0.04)          # 0.04 s ~ how long the probe move itself takes
        p1 = acquire_point(tracker, since=t + CAM_LATENCY)
        cols.append(((p1[0] - p0[0]) / delta, (p1[1] - p0[1]) / delta))

        t = arm.move(-d[0], -d[1])
        p0 = acquire_point(tracker, since=t + CAM_LATENCY)

    J = [[cols[0][0], cols[1][0]],
         [cols[0][1], cols[1][1]]]
    det = J[0][0] * J[1][1] - J[0][1] * J[1][0]
    print("Initial Jacobian (px/deg):", J, " det =", round(det, 3))
    if abs(det) < 1.0:
        print("WARNING: J is nearly singular. Check the dot tracking / pick a start pose away from fully stretched.")
    delay = CAM_DELAY
    if delays:
        delay = min(max(sum(delays) / len(delays), 0.05), 0.6)
        print("Measured camera delay: {:.2f} s".format(delay))
    else:
        print("Could not time the camera delay; using {:.2f} s".format(delay))
    return J, delay


# ------------------------------------------------------------------
# Parts 2.2 - 2.5: velocity controller
# ------------------------------------------------------------------

class Controller:
    """Turns image error into smooth joint-speed commands and keeps the Jacobian up to date (Broyden)."""

    def __init__(self, tracker, arm, J, delay=CAM_DELAY):
        self.tracker, self.arm, self.J, self.delay = tracker, arm, J, delay
        self.w = [0.0, 0.0]          # joint speeds currently commanded (deg/s)
        self.t_cmd = time.time()
        self.anchor = None           # (q, p) at the last Jacobian update
        self.stopped_at = None       # when we last commanded zero speed (None while moving)
        self._said = {}

    def say(self, msg, every=1.0):
        """print() at most once per `every` seconds for messages starting the same way (the loop runs at 10 Hz)."""
        now = time.time()
        key = msg[:14]
        if now - self._said.get(key, -1e9) >= every:
            self._said[key] = now
            print(msg)

    def hold(self):
        """Stop the motors (and keep telling the brick so its watchdog stays happy)."""
        self.w = [0.0, 0.0]
        self.arm.drive(0.0, 0.0)
        self.t_cmd = time.time()
        if self.stopped_at is None:
            self.stopped_at = self.t_cmd

    def steer(self, e, stop=False):
        """
        One control cycle (2.4 + 2.5): desired joint speed qdot = GAIN * J+ * e, direction-preserving speed cap,
        then slew-limited so the commanded speed ramps instead of jumping. stop=True aims for zero speed instead
        (a smooth stop). Returns False if J is degenerate.
        """
        Jp = damped_pinv(self.J)
        if Jp is None:
            return False
        des = matrix_multiply(Jp, e)
        d = [GAIN * des[0][0], GAIN * des[1][0]]
        m = max(abs(d[0]), abs(d[1]))
        if stop:
            d = [0.0, 0.0]
        elif m > MAX_SPEED:
            d = [x * MAX_SPEED / m for x in d]
        elif 0.0 < m < MIN_SPEED:
            d = [x * MIN_SPEED / m for x in d]

        now = time.time()
        dt = min(max(now - self.t_cmd, 0.02), 2 * CTRL_DT)   # capped: a stale t_cmd must not allow a big jump
        delta = [d[0] - self.w[0], d[1] - self.w[1]]
        n = max(abs(delta[0]), abs(delta[1]))
        lim = MAX_ACCEL * dt
        if n > lim:
            delta = [x * lim / n for x in delta]
        self.w = [self.w[0] + delta[0], self.w[1] + delta[1]]

        self.arm.drive(self.w[0], self.w[1])
        self.t_cmd = time.time()
        self.stopped_at = None
        if not stop:
            self.say("err {:6.1f} px  ->  base {:6.1f} deg/s, joint {:6.1f} deg/s".format(
                vector_norm(e), self.w[0], self.w[1]), every=0.5)
        return True

    def ramp_down(self):
        """Smooth stop: ramp the commanded speed to zero at MAX_ACCEL, then hold. (hold() alone stops at once.)"""
        while abs(self.w[0]) > 0.5 or abs(self.w[1]) > 0.5:
            self.steer([[0.0], [0.0]], stop=True)
            time.sleep(CTRL_DT)
        self.hold()

    def learn(self, p, t_img):
        """
        Part 2.3 Broyden update, matching the image taken at t_img with the joint angles the arm had when that
        image was captured (t_img - camera delay). Only updates after the arm has moved LEARN_DQ degrees.
        """
        q = self.arm.q_at(t_img - self.delay)
        if q is None:
            return
        if self.anchor is None:
            self.anchor = (q, p)
            return
        qa, pa = self.anchor
        dq = [[q[0] - qa[0]], [q[1] - qa[1]]]
        if vector_norm(dq) < LEARN_DQ:
            return
        dy = [[p[0] - pa[0]], [p[1] - pa[1]]]
        self.J = broyden_update(self.J, dq, dy)
        self.anchor = (q, p)

    def relearn(self):
        """Jacobian unusable: stop and probe it again from scratch."""
        self.hold()
        self.J, self.delay = estimate_jacobian(self.tracker, self.arm)
        self.anchor = None