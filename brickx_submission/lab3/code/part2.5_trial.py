#!/usr/bin/env python3
# RUN ON LAPTOP (Python 3.6).   Usage:  python3 part2_trial.py
#
# Trial mode: for each trial the target position is measured ONCE (when you press Enter) and latched,
# the arm drives to that fixed point, stops, and the result is appended to uvs_trials.csv.

# Lost end-effector dot: the arm stops moving and waits; after LOST_TIMEOUT s the trial ends.
import csv
import os
import time

import uvs_common as C
from uvs_common import (acquire_point, acquire_goal, move, plan_step, broyden_update,
                        estimate_jacobian, vector_norm, STOP_PX, HYST, CAM_LATENCY, OBS_TIMEOUT)

HOLD_N       = 3      # consecutive "reached" measurements required to stop
MAX_ITERS    = 60     # give up on a trial after this many moves
LOST_TIMEOUT = 5.0    # s: end the trial if the end effector stays hidden this long


def servo_trial(tracker, server, queue, J):
    """
    Returns (J, p, g, dist, iterations, status); p, g, dist are the last known values.
    status: "converged" | "max_iters" | "ee_lost" | "ee_lost_near_goal"
    """
    p = acquire_point(tracker)
    g = acquire_goal(tracker)                       # latched for the whole trial
    print("Target latched at ({:.0f},{:.0f})".format(g[0], g[1]))
    reached = 0
    iters = 0

    def lost(dist):
        return "ee_lost_near_goal" if dist < 3 * STOP_PX else "ee_lost"

    while True:
        e = [[g[0] - p[0]], [g[1] - p[1]]]
        dist = vector_norm(e)

        # --- 2.2 stopping criterion (hysteresis so we don't chatter at the threshold) ---
        thresh = STOP_PX * HYST if reached else STOP_PX
        if dist < thresh:
            reached += 1
            if reached >= HOLD_N:
                return J, p, g, dist, iters, "converged"
            pn = acquire_point(tracker, timeout=LOST_TIMEOUT)    # arm is still; re-measure
            if pn is None:
                return J, p, g, dist, iters, lost(dist)
            p = pn
            continue
        reached = 0

        if iters >= MAX_ITERS:
            return J, p, g, dist, iters, "max_iters"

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
        iters += 1
        p_next = tracker.measure('point', t_done + CAM_LATENCY, timeout=OBS_TIMEOUT)
        if p_next is None:
            # End effector hidden after the move: STOP and wait. The arm is stationary, so the
            # displacement seen once it reappears still belongs to this step's (d1, d2).
            p_next = acquire_point(tracker, timeout=LOST_TIMEOUT)
            if p_next is None:
                return J, p, g, dist, iters, lost(dist)

        # --- 2.3 Broyden update ---
        dy = [[p_next[0] - p[0]], [p_next[1] - p[1]]]
        J = broyden_update(J, [[d1], [d2]], dy)
        p = p_next


def main():
    tracker, server, queue = C.connect()
    try:
        J = estimate_jacobian(tracker, server, queue)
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
                J, p, g, dist, iters, status = servo_trial(tracker, server, queue, J)
                w.writerow([trial, round(g[0], 1), round(g[1], 1), round(p[0], 1), round(p[1], 1),
                            round(dist, 1), iters, status, round(time.time() - t0, 1)])
                f.flush()
                print("Trial {}: target=({:.0f},{:.0f}) final=({:.0f},{:.0f}) error={:.1f}px iters={} status={}".format(
                    trial, g[0], g[1], p[0], p[1], dist, iters, status))
    except KeyboardInterrupt:
        print("\nShutting down...")
    finally:
        server.sendTermination()


if __name__ == "__main__":
    main()