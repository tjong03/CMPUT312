#!/usr/bin/env python3
# RUN ON LAPTOP (Python 3.6).   Usage:  python3 part2_trial.py
#
# Trial mode: for each trial the target position is measured ONCE (when you press Enter) and latched, the arm glides
# to that fixed point with continuous speed control, stops, and the result is appended to uvs_trials.csv.
# Because the target is never re-measured, the arm covering it cannot disturb the trial.
#
# Lost end-effector dot: the arm stops and waits; after LOST_TIMEOUT s the trial ends.
import csv
import os
import time

import uvs_common as C
from uvs_common import (Controller, estimate_jacobian, acquire_point, acquire_goal, latest, vector_norm,
                        STOP_PX, HYST, CAM_LATENCY, CTRL_DT, OBS_TIMEOUT)

LOST_TIMEOUT = 5.0    # s: end the trial if the end effector stays hidden this long
MAX_TIME     = 60.0   # s: give up on a trial after this long
SETTLE_N     = 5      # fresh detections used to confirm the arm really stopped on target


def servo_trial(tracker, arm, ctl):
    """
    Returns (p, g, dist, cycles, status); p, g, dist are the last known values.
    status: "converged" | "timeout" | "ee_lost" | "ee_lost_near_goal"
    """
    p = acquire_point(tracker)
    g = acquire_goal(tracker)                       # latched for the whole trial
    print("Target latched at ({:.0f},{:.0f})".format(g[0], g[1]))
    dist = vector_norm([[g[0] - p[0]], [g[1] - p[1]]])
    t0 = time.time()
    lost_since = None
    cycles = 0
    ctl.anchor = None

    def lost():
        return "ee_lost_near_goal" if dist < 3 * STOP_PX else "ee_lost"

    while True:
        if time.time() - t0 > MAX_TIME:
            ctl.hold()
            return p, g, dist, cycles, "timeout"

        r = latest(tracker, 'point')
        if r is None:
            # End effector hidden: STOP and wait for it.
            ctl.hold()
            ctl.anchor = None
            if lost_since is None:
                lost_since = time.time()
            elif time.time() - lost_since > LOST_TIMEOUT:
                return p, g, dist, cycles, lost()
            ctl.say("End-effector dot not visible - holding still...")
            time.sleep(CTRL_DT)
            continue
        lost_since = None

        p, t_img = r
        ctl.learn(p, t_img)
        e = [[g[0] - p[0]], [g[1] - p[1]]]
        dist = vector_norm(e)

        # --- 2.2 stopping criterion: stop, let the arm settle, confirm with fresh images ---
        if dist < STOP_PX:
            ctl.ramp_down()
            ps = tracker.measure('point', ctl.stopped_at + CAM_LATENCY, n=SETTLE_N, timeout=OBS_TIMEOUT)
            if ps is None:
                continue                            # hidden after stopping: the lost-dot branch above handles it
            p = ps
            dist = vector_norm([[g[0] - p[0]], [g[1] - p[1]]])
            if dist < STOP_PX * HYST:
                return p, g, dist, cycles, "converged"
            print("Drifted to {:.1f} px after stopping - continuing".format(dist))
            continue

        if not ctl.steer(e):
            print("Warning: Jacobian degenerate. Re-estimating.")
            ctl.relearn()
            continue
        cycles += 1
        time.sleep(CTRL_DT)


def main():
    tracker, arm = C.connect()
    try:
        J, delay = estimate_jacobian(tracker, arm)
        ctl = Controller(tracker, arm, J, delay)
        new_file = not os.path.exists("uvs_trials.csv")
        with open("uvs_trials.csv", "a", newline="") as f:
            w = csv.writer(f)
            if new_file:
                w.writerow(["trial", "target_u", "target_v", "final_u", "final_v",
                            "error_px", "cycles", "status", "seconds"])
            trial = 0
            while True:
                cmd = input("\nPlace the target, then press Enter to run a trial (q to quit): ")
                if cmd.strip().lower() == "q":
                    break
                trial += 1
                t0 = time.time()
                p, g, dist, cycles, status = servo_trial(tracker, arm, ctl)
                w.writerow([trial, round(g[0], 1), round(g[1], 1), round(p[0], 1), round(p[1], 1),
                            round(dist, 1), cycles, status, round(time.time() - t0, 1)])
                f.flush()
                print("Trial {}: target=({:.0f},{:.0f}) final=({:.0f},{:.0f}) error={:.1f}px cycles={} status={}".format(
                    trial, g[0], g[1], p[0], p[1], dist, cycles, status))
    except KeyboardInterrupt:
        print("\nShutting down...")
    finally:
        arm.close()


if __name__ == "__main__":
    main()