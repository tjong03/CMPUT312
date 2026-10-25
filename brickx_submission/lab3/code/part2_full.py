
#!/usr/bin/env python3
import time
import math
from queue import Queue
from server import Server
from color_tracking import Tracker


def estimate_jacobian(tracker, server, queue, delta_theta=5.0):
    """
    Part 2.1: Estimate the initial image Jacobian using finite differences.
    """
    print("Estimating initial Image Jacobian...")

    while tracker.point == (0, 0):
        time.sleep(0.5)

    u0, v0 = tracker.point

    # Step 1: Perturb Joint 1
    server.sendAngles(delta_theta, 0.0, queue)
    queue.get()
    time.sleep(1.0)

    u1, v1 = tracker.point

    J_00 = (u1 - u0) / delta_theta
    J_10 = (v1 - v0) / delta_theta

    # Return Joint 1 to its original position
    server.sendAngles(-delta_theta, 0.0, queue)
    queue.get()
    time.sleep(1.0)

    # Step 2: Perturb Joint 2
    server.sendAngles(0.0, delta_theta, queue)
    queue.get()
    time.sleep(1.0)

    u2, v2 = tracker.point

    J_01 = (u2 - u0) / delta_theta
    J_11 = (v2 - v0) / delta_theta

    # Return Joint 2 to its original position
    server.sendAngles(0.0, -delta_theta, queue)
    queue.get()
    time.sleep(1.0)

    J = [
        [J_00, J_01],
        [J_10, J_11]
    ]

    print("Initial Jacobian:")
    print(J)

    return J


def pseudoinverse_2x2(J):
    """
    Calculate the inverse of a 2x2 matrix.
    If nearly singular, use a regularized pseudoinverse.
    """
    a, b = J[0]
    c, d = J[1]

    det = a * d - b * c

    if abs(det) >= 1e-6:
        return [
            [d / det, -b / det],
            [-c / det, a / det]
        ]

    # Regularized pseudoinverse:
    # (J^T J + lambda I)^-1 J^T
    lam = 0.01

    m00 = a * a + c * c + lam
    m01 = a * b + c * d
    m11 = b * b + d * d + lam

    det_m = m00 * m11 - m01 * m01

    if abs(det_m) < 1e-12:
        return [
            [0.0, 0.0],
            [0.0, 0.0]
        ]

    inv00 = m11 / det_m
    inv01 = -m01 / det_m
    inv11 = m00 / det_m

    return [
        [
            inv00 * a + inv01 * b,
            inv00 * c + inv01 * d
        ],
        [
            inv01 * a + inv11 * b,
            inv01 * c + inv11 * d
        ]
    ]


def main():
    host = "192.168.0.2"
    port = 9999

    server = Server(host, port)
    queue = Queue()

    print("Initializing Camera Tracker...")
    tracker = Tracker('g', 'r')
    time.sleep(2)

    try:
        # Part 2.1: Estimate initial image Jacobian
        J = estimate_jacobian(
            tracker,
            server,
            queue,
            delta_theta=5.0
        )

        print("\nStarting Continuous Visual Servoing Loop...")

        Kp = 0.15
        alpha = 0.5
        error_threshold = 15.0

        while True:
            point = tracker.point
            goal = tracker.goal

            if point != (0, 0) and goal != (0, 0):

                # Current point and goal coordinates
                u, v = point
                gu, gv = goal

                # Part 2.2: Calculate image-space error
                error = [
                    gu - u,
                    gv - v
                ]

                distance = math.sqrt(
                    error[0] ** 2 + error[1] ** 2
                )

                # Part 2.6: Moving target tracking
                if distance < error_threshold:
                    print(
                        "Target reached (Error: "
                        + str(round(distance, 2))
                        + " px). Tracking..."
                    )
                    time.sleep(0.5)
                    continue

                # Part 2.4: Calculate motion update
                J_inv = pseudoinverse_2x2(J)

                dq = [
                    Kp * (
                        J_inv[0][0] * error[0]
                        + J_inv[0][1] * error[1]
                    ),
                    Kp * (
                        J_inv[1][0] * error[0]
                        + J_inv[1][1] * error[1]
                    )
                ]

                d_theta1 = dq[0]
                d_theta2 = dq[1]

                # Part 2.5: Update motor joint angles
                print(
                    "Tracking Target -> Base: "
                    + str(round(d_theta1, 2))
                    + "°, Joint: "
                    + str(round(d_theta2, 2))
                    + "°"
                )

                server.sendAngles(
                    d_theta1,
                    d_theta2,
                    queue
                )
                queue.get()

                time.sleep(0.1)

                # Part 2.3: Broyden Jacobian update
                new_point = tracker.point

                if new_point != (0, 0):
                    u_next, v_next = new_point

                    # Change in image position
                    dy = [
                        u_next - u,
                        v_next - v
                    ]

                    # Calculate J * dq
                    Jdq = [
                        J[0][0] * dq[0] + J[0][1] * dq[1],
                        J[1][0] * dq[0] + J[1][1] * dq[1]
                    ]

                    # Calculate dy - J*dq
                    residual = [
                        dy[0] - Jdq[0],
                        dy[1] - Jdq[1]
                    ]

                    # Calculate dq^T * dq
                    dq_squared = (
                        dq[0] ** 2 + dq[1] ** 2
                    )

                    if dq_squared > 1e-6:
                        # Broyden rank-one update
                        J[0][0] += (
                            alpha * residual[0] * dq[0]
                            / dq_squared
                        )

                        J[0][1] += (
                            alpha * residual[0] * dq[1]
                            / dq_squared
                        )

                        J[1][0] += (
                            alpha * residual[1] * dq[0]
                            / dq_squared
                        )

                        J[1][1] += (
                            alpha * residual[1] * dq[1]
                            / dq_squared
                        )

            else:
                print("Waiting for both dots to be visible...")
                time.sleep(0.5)

    except KeyboardInterrupt:
        print("Shutting down...")

    finally:
        server.sendTermination()


if __name__ == "__main__":
    main()
