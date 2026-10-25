#!/usr/bin/env python3
# RUN ON LAPTOP (Python 3.6).   Usage:  python3 part2_track.py     (Ctrl-C to stop)
#
# Track mode: the target is re-measured every iteration and the arm follows it continuously.
#   * target (red) hidden          -> keep driving toward its LAST KNOWN position
#   * end effector (green) hidden  -> stop moving and wait until it is visible again
import time

import uvs_common as C
from uvs_common import (acquire_point, move, plan_step, broyden_update, estimate_jacobian,
                        vector_norm, STOP_PX, HYST, CAM_LATENCY, OBS_TIMEOUT, GOAL_TIMEOUT)


def refresh(tracker, p, g):
    """Re-measure while the arm is stationary. Hidden end effector -> wait for it; hidden target -> keep last known."""
    t0 = time.time()
    p = acquire_point(tracker, since=t0)
    gn = tracker.measure('goal', t0, n=3, timeout=GOAL_TIMEOUT)
    if gn is not None:
        return p, gn
    print("Target not visible - keeping last known position {}".format(
        "(none yet)" if g is None else "({:.0f},{:.0f})".format(g[0], g[1])))
    return p, g


def servo_track(tracker, server, queue, J):
    """Never returns (Ctrl-C to stop)."""
    p = acquire_point(tracker)
    g = tracker.measure('goal', time.time(), n=3, timeout=GOAL_TIMEOUT)   # may be None for now
    reached = False

    while True:
        if g is None:                               # target has never been seen: nothing to aim at
            print("Waiting for the target dot...")
            p, g = refresh(tracker, p, g)
            continue

        e = [[g[0] - p[0]], [g[1] - p[1]]]
        dist = vector_norm(e)

        # --- 2.2 stopping criterion: hold still while within tolerance, re-engage if the target moves away ---
        if dist < (STOP_PX * HYST if reached else STOP_PX):
            reached = True
            p, g = refresh(tracker, p, g)
            continue
        reached = False

        # --- 2.4 motion update ---
        step = plan_step(J, e)
        if step is None:
            print("Warning: Jacobian degenerate. Re-estimating.")
            J = estimate_jacobian(tracker, server, queue)
            p = acquire_point(tracker)
            continue
        d1, d2 = step
        print("err {:6.1f} px  ->  base {:6.2f} deg, joint {:6.2f} deg".format(dist, d1, d2))

        # --- 2.5 apply, then wait for a *fresh* image before measuring ---
        t_done = move(server, queue, d1, d2)
        since = t_done + CAM_LATENCY
        p_next = tracker.measure('point', since, timeout=OBS_TIMEOUT)
        g_next = tracker.measure('goal', since, n=3, timeout=GOAL_TIMEOUT)
        if p_next is None:
            # End effector hidden after the move: STOP and wait. The arm is stationary, so the
            # displacement seen once it reappears still belongs to this step's (d1, d2).
            p_next = acquire_point(tracker)
        if g_next is not None:
            g = g_next
        else:
            print("Target not visible - continuing to last known position ({:.0f},{:.0f})".format(g[0], g[1]))

        # --- 2.3 Broyden update ---
        dy = [[p_next[0] - p[0]], [p_next[1] - p[1]]]
        J = broyden_update(J, [[d1], [d2]], dy)
        p = p_next


def main():
    tracker, server, queue = C.connect()
    try:
        J = estimate_jacobian(tracker, server, queue)
        print("\nTracking (Ctrl-C to stop). Move the red target around.")
        servo_track(tracker, server, queue, J)
    except KeyboardInterrupt:
        print("\nShutting down...")
    finally:
        server.sendTermination()


if __name__ == "__main__":
    main()