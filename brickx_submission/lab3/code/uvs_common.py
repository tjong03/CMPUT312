# Shared pieces for part2_trial.py and part2_track.py (laptop, Python 3.6, pure-python 2x2 linear algebra).
import math
import time
from queue import Queue
from server import Server
from color_tracking2 import Tracker

# variables)
CAM_LATENCY = 0.30   # s: wait this long after the motors stop before trusting the image
KP          = 0.5    # fraction of the image error removed per step (0 < KP <= 1)
ALPHA       = 0.3    # Broyden update strength (0 = frozen Jacobian, 1 = full secant update)
DAMPING     = 0.05   # damped-least-squares damping, relative to J's typical singular value
MAX_STEP    = 12.0   # deg: cap on the LARGER joint step per iteration (direction is preserved)
MIN_DQ      = 1.0    # deg: below this, image motion is buried in tracker noise -> skip Broyden update
STOP_PX     = 10.0   # image error (px) below which the target counts as "reached"
HYST        = 1.5    # once reached, don't restart motion until error exceeds HYST * STOP_PX
DELTA_THETA = 8.0    # deg: probe size for the initial Jacobian
OBS_TIMEOUT  = 1.5   # s: how long to wait for fresh end-effector detections before calling it "not visible"
GOAL_TIMEOUT = 0.4   # s: same for the target (short: a covered target is expected, don't stall the loop)

# linear-alg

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
    inverse would command huge joint steps. lambda is scaled to J's own size because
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


def limit_step(d1, d2, max_step=MAX_STEP):
    """Scale (d1, d2) uniformly so the larger component is <= max_step.
    Clamping each joint separately would bend the direction of travel."""
    m = max(abs(d1), abs(d2))
    if m > max_step:
        s = max_step / m
        return d1 * s, d2 * s
    return d1, d2


def plan_step(J, e):
    """Part 2.4:  dq = Kp * J+ * e, direction-preserving step limit. Returns (d1, d2) or None if J is degenerate."""
    Jp = damped_pinv(J)
    if Jp is None:
        return None
    dq = scalar_multiply(KP, matrix_multiply(Jp, e))
    return limit_step(dq[0][0], dq[1][0])


def broyden_update(J, dq, dy, alpha=ALPHA):
    """Part 2.3:  J <- J + alpha * (dy - J dq) dq^T / (dq^T dq)"""
    dq_T = matrix_transpose(dq)
    dq_T_dq = matrix_multiply(dq_T, dq)[0][0]
    if dq_T_dq < MIN_DQ ** 2:
        return J     # step too small: the measured dy is mostly noise
    resid = matrix_subtract(dy, matrix_multiply(J, dq))
    return matrix_add(J, scalar_multiply(alpha / dq_T_dq, matrix_multiply(resid, dq_T)))


# Robot / camera connection 

def connect(port=9999):
    """Start the camera tracker, wait for the EV3 client, return (tracker, server, queue)."""
    print("Initializing Camera Tracker...")
    tracker = Tracker('g', 'r')   # 'g' = end effector sticker, 'r' = target
    time.sleep(2)
    print("Waiting for EV3 client to connect on port", port)
    server = Server("::", port)   # '::' accepts IPv6 connections from USB tethering (fe80::...)
    return tracker, server, Queue()


def move(server, queue, d1, d2):
    """Send a relative joint move, block until the brick says DONE, return the time it finished."""
    server.sendAngles(d1, d2, queue)
    queue.get()
    return time.time()


def acquire_point(tracker, since=None, timeout=None):
    """
    Fresh end-effector position. If the dot isn't visible the arm is NOT moved.
    """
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


# Part 2.1: initial Jacobian

def estimate_jacobian(tracker, server, queue, delta=DELTA_THETA):
    """
    Columns of J are the image-plane velocity of the end effector per degree of each motor:
        J = [[du/dtheta1, du/dtheta2],
             [dv/dtheta1, dv/dtheta2]]      (px / deg)
    Each joint is probed alone with a finite difference; the baseline is re-measured after
    each probe returns so gear backlash doesn't leak into the next column. If the dot is
    hidden at any point the arm waits (it never raises).
    """
    print("Estimating initial Image Jacobian...")
    p0 = acquire_point(tracker)
    cols = []
    for axis in (0, 1):
        d = [0.0, 0.0]
        d[axis] = delta
        t = move(server, queue, d[0], d[1])
        p1 = acquire_point(tracker, since=t + CAM_LATENCY)
        cols.append(((p1[0] - p0[0]) / delta, (p1[1] - p0[1]) / delta))

        t = move(server, queue, -d[0], -d[1])
        p0 = acquire_point(tracker, since=t + CAM_LATENCY)

    J = [[cols[0][0], cols[1][0]],
         [cols[0][1], cols[1][1]]]
    det = J[0][0] * J[1][1] - J[0][1] * J[1][0]
    print("Initial Jacobian (px/deg):", J, " det =", round(det, 3))
    if abs(det) < 1.0:
        print("WARNING: J is nearly singular. Check the dot tracking / pick a start pose away from fully stretched.")
    return J