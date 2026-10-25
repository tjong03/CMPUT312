
#!/usr/bin/env python3
# RUN ON LAPTOP (Python 3.6). Pure-python 2x2 linear algebra, same style as before.
#
# Usage:
#   python3 part2_full.py trial   # per trial: latch the target position once, drive to it, stop, log to uvs_trials.csv
#   python3 part2_full.py track   # follow the target continuously until Ctrl-C
#
# Lost-dot behaviour (both modes):
#   * target (red) hidden      -> keep driving toward its LAST KNOWN position
#   * end effector (green) hidden -> stop moving and wait until it is visible again (trial mode gives up after LOST_TIMEOUT)
#   * nothing in here raises on a lost dot
import csv
import math
import os
import sys
import time
from queue import Queue
from server import Server
from color_tracking import Tracker


# ------------------------------------------------------------------
# Tunables
# ------------------------------------------------------------------
CAM_LATENCY = 0.30   # s: wait this long after the motors stop before trusting the image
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
OBS_TIMEOUT  = 1.5   # s: how long to wait for fresh end-effector detections before calling it "not visible"
GOAL_TIMEOUT = 0.4   # s: same for the target (short: a covered target is expected, don't stall the loop)
LOST_TIMEOUT = 5.0   # s: trial mode only - end the trial if the end effector stays hidden this long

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


def acquire_point(tracker, since=None, timeout=None):
    """
    Fresh end-effector position. If the dot isn't visible the arm is NOT moved: we just keep
    looking until it is (timeout=None) or until `timeout` seconds have passed (returns None).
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


def measure_still(tracker, p, g, track, ee_timeout):
    """
    Re-measure while the arm is stationary. Returns (p, g, ee_ok).
    A hidden target keeps its last known position; a hidden end effector is waited for
    (ee_ok=False only if ee_timeout expires). In trial mode the goal is never re-measured.
    """
    t0 = time.time()
    pn = tracker.measure('point', t0, timeout=OBS_TIMEOUT)
    if pn is None:
        pn = acquire_point(tracker, timeout=ee_timeout)
        if pn is None:
            return p, g, False
    if track:
        gn = tracker.measure('goal', t0, n=3, timeout=GOAL_TIMEOUT)
        if gn is not None:
            g = gn
        else:
            print("Target not visible - keeping last known position {}".format(
                "(none yet)" if g is None else "({:.0f},{:.0f})".format(g[0], g[1])))
    return pn, g, True


# ------------------------------------------------------------------
# Part 2.1: initial Jacobian
# ------------------------------------------------------------------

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
    Returns (J, p, g, dist, iterations, status).  p, g, dist are the last known values.
    status: "converged" | "max_iters" | "ee_lost" | "ee_lost_near_goal"

    track_forever=False (trial): the target position is measured ONCE here and latched, so the arm
        covering the target later cannot affect the trial. Stops after HOLD_N consecutive
        measurements within STOP_PX.
    track_forever=True: the target is re-measured every iteration; if it is hidden the last known
        position is used. Never returns (Ctrl-C to stop).
    """
    ee_timeout = None if track_forever else LOST_TIMEOUT

    p = acquire_point(tracker)
    if track_forever:
        g = tracker.measure('goal', time.time(), n=3, timeout=GOAL_TIMEOUT)   # may be None for now
    else:
        g = acquire_goal(tracker)
        print("Target latched at ({:.0f},{:.0f})".format(g[0], g[1]))
    reached = 0
    iters = 0

    while True:
        if g is None:                       # track mode and the target has never been seen
            print("Waiting for the target dot...")
            p, g, ok = measure_still(tracker, p, g, track_forever, ee_timeout)
            if not ok:
                return J, p, g, float('nan'), iters, "ee_lost"
            continue

        e = [[g[0] - p[0]], [g[1] - p[1]]]
        dist = vector_norm(e)

        # --- 2.2 stopping criterion (with hysteresis so we don't chatter at the threshold) ---
        thresh = STOP_PX * HYST if reached else STOP_PX
        if dist < thresh:
            reached += 1
            if not track_forever and reached >= HOLD_N:
                return J, p, g, dist, iters, "converged"
            p, g, ok = measure_still(tracker, p, g, track_forever, ee_timeout)   # arm is still; refresh
            if not ok:
                return J, p, g, dist, iters, ("ee_lost_near_goal" if dist < 3 * STOP_PX else "ee_lost")
            continue
        reached = 0

        if not track_forever and iters >= MAX_ITERS:
            return J, p, g, dist, iters, "max_iters"

        # --- 2.4 motion update:  dq = Kp * J+ * e,  direction-preserving step limit ---
        Jp = damped_pinv(J)
        if Jp is None:
            print("Warning: Jacobian degenerate. Re-estimating.")
            J = estimate_jacobian(tracker, server, queue)
            p = acquire_point(tracker)
            continue
        dq_cmd = scalar_multiply(KP, matrix_multiply(Jp, e))
        d1, d2 = limit_step(dq_cmd[0][0], dq_cmd[1][0])

        print("err {:6.1f} px  ->  base {:6.2f} deg, joint {:6.2f} deg".format(dist, d1, d2))

        # --- 2.5 apply, then wait for a *fresh* image before measuring ---
        t_done = move(server, queue, d1, d2)
        iters += 1
        since = t_done + CAM_LATENCY
        p_next = tracker.measure('point', since, timeout=OBS_TIMEOUT)
        g_next = tracker.measure('goal', since, n=3, timeout=GOAL_TIMEOUT) if track_forever else None

        if p_next is None:
            # End effector hidden after the move: STOP and wait for it. The arm is stationary now, so
            # the displacement seen once it reappears still belongs to this step's (d1, d2).
            p_next = acquire_point(tracker, timeout=ee_timeout)
            if p_next is None:
                return J, p, g, dist, iters, ("ee_lost_near_goal" if dist < 3 * STOP_PX else "ee_lost")
        if track_forever:
            if g_next is not None:
                g = g_next
            else:
                print("Target not visible - continuing to last known position ({:.0f},{:.0f})".format(g[0], g[1]))

        # --- 2.3 Broyden update from the measured image displacement ---
        dy = [[p_next[0] - p[0]], [p_next[1] - p[1]]]
        J = broyden_update(J, [[d1], [d2]], dy)

        p = p_next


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
                                "error_px", "iterations", "status", "seconds"])
                trial = 0
                while True:
                    cmd = input("\nPlace the target, then press Enter to run a trial (q to quit): ")
                    if cmd.strip().lower() == "q":
                        break
                    trial += 1
                    t0 = time.time()
                    J, p, g, dist, iters, status = servo(tracker, server, queue, J, track_forever=False)
                    w.writerow([trial, round(g[0], 1), round(g[1], 1), round(p[0], 1), round(p[1], 1),
                                round(dist, 1), iters, status, round(time.time() - t0, 1)])
                    f.flush()
                    print("Trial {}: target=({:.0f},{:.0f}) final=({:.0f},{:.0f}) error={:.1f}px iters={} status={}".format(
                        trial, g[0], g[1], p[0], p[1], dist, iters, status))

    except KeyboardInterrupt:
        print("\nShutting down Visual Servoing Loop...")

    finally:
        server.sendTermination()


if __name__ == "__main__":
    main()
