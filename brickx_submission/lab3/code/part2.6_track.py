#!/usr/bin/env python3
# RUN ON LAPTOP (Python 3.6).   Usage:  python3 part2_track.py     (Ctrl-C to stop)
#
# Track mode: the arm follows the target continuously with smooth speed control.
#   * target (orange) hidden       -> keep driving toward its LAST KNOWN position
#   * end effector (green) hidden  -> stop moving and wait until it is visible again
import time

import uvs_common as C
from uvs_common import (Controller, estimate_jacobian, latest, vector_norm, STOP_PX, HYST, CTRL_DT)


def servo_track(tracker, arm, ctl):
    """Never returns (Ctrl-C to stop)."""
    g = None
    reached = False

    while True:
        gr = latest(tracker, 'goal')
        if gr is not None:
            g = gr[0]
        else:
            ctl.say("Target not visible - using last known position {}".format(
                "(none yet)" if g is None else "({:.0f},{:.0f})".format(g[0], g[1])), every=2.0)

        r = latest(tracker, 'point')
        if r is None:
            ctl.hold()                              # end effector hidden: STOP and wait for it
            ctl.anchor = None
            ctl.say("End-effector dot not visible - holding still...")
            time.sleep(CTRL_DT)
            continue
        p, t_img = r
        ctl.learn(p, t_img)

        if g is None:                               # target has never been seen: nothing to aim at
            ctl.hold()
            ctl.say("Waiting for the target dot...")
            time.sleep(CTRL_DT)
            continue

        e = [[g[0] - p[0]], [g[1] - p[1]]]
        dist = vector_norm(e)

        # --- 2.2 hold still while within tolerance, re-engage when the target moves away (with hysteresis) ---
        if dist < (STOP_PX * HYST if reached else STOP_PX):
            reached = True
            ctl.steer(e, stop=True)                 # glide to a stop; keeps commanding 0 afterwards
            time.sleep(CTRL_DT)
            continue
        reached = False

        if not ctl.steer(e):
            print("Warning: Jacobian degenerate. Re-estimating.")
            ctl.relearn()
            continue
        time.sleep(CTRL_DT)


def main():
    tracker, arm = C.connect()
    try:
        J, delay = estimate_jacobian(tracker, arm)
        ctl = Controller(tracker, arm, J, delay)
        print("\nTracking (Ctrl-C to stop). Move the target around.")
        servo_track(tracker, arm, ctl)
    except KeyboardInterrupt:
        print("\nShutting down...")
    finally:
        arm.close()


if __name__ == "__main__":
    main()