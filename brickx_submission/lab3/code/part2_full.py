#!/usr/bin/env python3
# RUN ON LAPTOP (Python 3.6). Pure-python 2x2 linear algebra, same style as before.
#
# Usage:
#   python3 part2_full.py trial   # stationary targets: runs to the stopping criterion, logs to uvs_trials.csv
#   python3 part2_full.py track   # moving target: runs until Ctrl-C
import csv
import math
import os
import sys
import time
from queue import Queue
from server import Server
from color_tracking2 import Tracker

# ------------------------------------------------------------------
# Tunables
# ------------------------------------------------------------------
CAM_LATENCY = 0.30   # s: wait this long after the motors stop before trusting the image (see note in README below)
KP          = 0.5    # fraction of the image error removed per step (0 < KP <= 1)
ALPHA       = 0.3    # Broyden update strength (0 = frozen Jacobian, 1 = full secant update)
DAMPING     = 0.05   # damped-least-squares damping, relative to J's typical singular value
MAX_STEP    = 12.0   # deg: cap on the LARGER joint step per iteration (direction is preserved)
MIN_DQ      = 1.0    # deg: below this, image motion is buried in tracker noise -> skip Broyden update
STOP_PX     = 10.0   # stopping criterion: image error (px) below which we call it "reached"
HOLD_N      = 3      # consecutive "reached" measurements required to stop in trial mode
HYST        = 1.5    # once reached, don't restart motion until error exceeds HYST * STOP_PX
MAX_ITERS   = 60     # give up on a trial after this many moves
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


# ------------------------------------------------------------------
# Robot / camera plumbing
# ------------------------------------------------------------------

def move(server, queue, d1, d2):
    """Send a relative joint move, block until the brick says DONE, return the time it finished."""
    server.sendAngles(d1, d2, queue)
    queue.get()
    return time.time()


def observe(tracker, since):
    """Fresh (point, goal) pixel positions captured after `since`, or None if either is lost."""
    p = tracker.measure('point', since)
    g = tracker.measure('goal', since)
    if p is None or g is None:
        return None
    return p, g


def reacquire(tracker):
    """Block until both dots are visible again. Never move the arm blind."""
    while True:
        obs = observe(tracker, time.time())
        if obs is not None:
            return obs
        print("Waiting for both green (end effector) and red (target) dots to be visible...")


# ------------------------------------------------------------------
# Part 2.1: initial Jacobian
# ------------------------------------------------------------------

def estimate_jacobian(tracker, server, queue, delta=DELTA_THETA):
    """
    Columns of J are the image-plane velocity of the end effector per degree of each motor:
        J = [[du/dtheta1, du/dtheta2],
             [dv/dtheta1, dv/dtheta2]]      (px / deg)
    Each joint is probed alone with a finite difference; the baseline is re-measured after
    each probe returns so gear backlash doesn't leak into the next column.
    """
    print("Estimating initial Image Jacobian...")
    p0 = reacquire(tracker)[0]
    cols = []
    for axis in (0, 1):
        d = [0.0, 0.0]
        d[axis] = delta
        t = move(server, queue, d[0], d[1])
        p1 = tracker.measure('point', t + CAM_LATENCY)
        if p1 is None:
            raise RuntimeError("Lost the end-effector dot during Jacobian estimation")
        cols.append(((p1[0] - p0[0]) / delta, (p1[1] - p0[1]) / delta))

        t = move(server, queue, -d[0], -d[1])
        p0 = tracker.measure('point', t + CAM_LATENCY)
        if p0 is None:
            raise RuntimeError("Lost the end-effector dot during Jacobian estimation")

    J = [[cols[0][0], cols[1][0]],
         [cols[0][1], cols[1][1]]]
    det = J[0][0] * J[1][1] - J[0][1] * J[1][0]
    print("Initial Jacobian (px/deg):", J, " det =", round(det, 3))
    if abs(det) < 1.0:
        print("WARNING: J is nearly singular. Check the dot tracking / pick a start pose away from fully stretched.")
    return J


# ------------------------------------------------------------------
# Parts 2.2 - 2.5: servo loop
# ------------------------------------------------------------------

def broyden_update(J, dq, dy, alpha=ALPHA):
    """J <- J + alpha * (dy - J dq) dq^T / (dq^T dq)"""
    dq_T = matrix_transpose(dq)
    dq_T_dq = matrix_multiply(dq_T, dq)[0][0]
    if dq_T_dq < MIN_DQ ** 2:
        return J     # step too small: the measured dy is mostly noise
    resid = matrix_subtract(dy, matrix_multiply(J, dq))
    return matrix_add(J, scalar_multiply(alpha / dq_T_dq, matrix_multiply(resid, dq_T)))


def servo(tracker, server, queue, J, track_forever):
    """
    Returns (J, p, g, dist, iterations, converged).
    track_forever=False: stop after HOLD_N consecutive measurements within STOP_PX (or MAX_ITERS moves).
    track_forever=True : never stop; hold still while within tolerance, re-engage if the target moves away.
    """
    p, g = reacquire(tracker)
    reached = 0
    iters = 0

    while True:
        e = [[g[0] - p[0]], [g[1] - p[1]]]
        dist = vector_norm(e)

        # --- 2.2 stopping criterion (with hysteresis so we don't chatter at the threshold) ---
        thresh = STOP_PX * HYST if reached else STOP_PX
        if dist < thresh:
            reached += 1
            if not track_forever and reached >= HOLD_N:
                return J, p, g, dist, iters, True
            p, g = reacquire(tracker)          # arm is still; just refresh the measurement
            continue
        reached = 0

        if not track_forever and iters >= MAX_ITERS:
            return J, p, g, dist, iters, False

        # --- 2.4 motion update:  dq = Kp * J+ * e,  direction-preserving step limit ---
        Jp = damped_pinv(J)
        if Jp is None:
            print("Warning: Jacobian degenerate. Re-estimating.")
            J = estimate_jacobian(tracker, server, queue)
            p, g = reacquire(tracker)
            continue
        dq_cmd = scalar_multiply(KP, matrix_multiply(Jp, e))
        d1, d2 = limit_step(dq_cmd[0][0], dq_cmd[1][0])

        print("err {:6.1f} px  ->  base {:6.2f} deg, joint {:6.2f} deg".format(dist, d1, d2))

        # --- 2.5 apply, then wait for a *fresh* image before measuring ---
        t_done = move(server, queue, d1, d2)
        iters += 1
        obs = observe(tracker, t_done + CAM_LATENCY)
        if obs is None:
            p, g = reacquire(tracker)          # lost something: re-measure, skip the Broyden update
            continue
        p_next, g_next = obs

        # --- 2.3 Broyden update from the measured image displacement ---
        dy = [[p_next[0] - p[0]], [p_next[1] - p[1]]]
        J = broyden_update(J, [[d1], [d2]], dy)

        p, g = p_next, g_next


# ------------------------------------------------------------------
# Main
# ------------------------------------------------------------------

def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else "trial"
    host = "::"          # accept IPv6 connections from USB tethering (fe80::...)
    port = 9999

    print("Initializing Camera Tracker...")
    tracker = Tracker('g', 'r')   # 'g' = end effector sticker, 'r' = target
    time.sleep(2)

    print("Waiting for EV3 client to connect on port", port)
    server = Server(host, port)
    queue = Queue()

    try:
        J = estimate_jacobian(tracker, server, queue)

        if mode == "track":
            print("\nTracking (Ctrl-C to stop). Move the red target around.")
            servo(tracker, server, queue, J, track_forever=True)
        else:
            new_file = not os.path.exists("uvs_trials.csv")
            with open("uvs_trials.csv", "a", newline="") as f:
                w = csv.writer(f)
                if new_file:
                    w.writerow(["trial", "target_u", "target_v", "final_u", "final_v",
                                "error_px", "iterations", "converged", "seconds"])
                trial = 0
                while True:
                    cmd = input("\nPlace the target, then press Enter to run a trial (q to quit): ")
                    if cmd.strip().lower() == "q":
                        break
                    trial += 1
                    t0 = time.time()
                    J, p, g, dist, iters, ok = servo(tracker, server, queue, J, track_forever=False)
                    w.writerow([trial, round(g[0], 1), round(g[1], 1), round(p[0], 1), round(p[1], 1),
                                round(dist, 1), iters, ok, round(time.time() - t0, 1)])
                    f.flush()
                    print("Trial {}: target=({:.0f},{:.0f}) final=({:.0f},{:.0f}) error={:.1f}px iters={} {}".format(
                        trial, g[0], g[1], p[0], p[1], dist, iters, "OK" if ok else "DID NOT CONVERGE"))

    except KeyboardInterrupt:
        print("\nShutting down Visual Servoing Loop...")

    finally:
        server.sendTermination()


if __name__ == "__main__":
    main()