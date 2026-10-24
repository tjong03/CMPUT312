#!/usr/bin/env python3
import time
import math
from queue import Queue
from server import Server
from color_tracking import Tracker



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
    return [
        [A[i][j] + B[i][j] for j in range(len(A[0]))]
        for i in range(len(A))
    ]


def matrix_subtract(A, B):
    return [
        [A[i][j] - B[i][j] for j in range(len(A[0]))]
        for i in range(len(A))
    ]


def scalar_multiply(scalar, A):
    return [
        [scalar * A[i][j] for j in range(len(A[0]))]
        for i in range(len(A))
    ]


def vector_norm(v):
    return math.sqrt(sum(x * x for row in v for x in row))


def matrix_inverse_2x2(A):
    """
    Calculates the inverse of a 2x2 matrix.
    Returns None if the matrix is singular.
    """
    a, b = A[0]
    c, d = A[1]

    determinant = a * d - b * c

    if abs(determinant) < 1e-10:
        return None

    return [
        [d / determinant, -b / determinant],
        [-c / determinant, a / determinant]
    ]


def pseudoinverse_2x2(A):
    """
    Calculates the pseudoinverse of a 2x2 matrix.
    For a nonsingular matrix, its pseudoinverse is its inverse.
    For a singular matrix, this implementation returns None.
    """
    return matrix_inverse_2x2(A)


def clamp(val, limit):
    """Clamps absolute magnitude of val to limit."""
    return max(-limit, min(limit, val))


def estimate_jacobian(tracker, server, queue, delta_theta=5.0):
    """
    Part 2.1: Estimates the initial Image Jacobian using finite differences.
    """
    print("Estimating initial Image Jacobian...")

    while tracker.point == (0, 0):
        print("Waiting for end-effector target dot to be visible...")
        time.sleep(0.5)

    u0, v0 = tracker.point

    # Step 1: Perturb Joint 1
    server.sendAngles(delta_theta, 0.0, queue)
    queue.get()
    time.sleep(1.0)

    u1, v1 = tracker.point

    J_00 = (u1 - u0) / delta_theta
    J_10 = (v1 - v0) / delta_theta

    # Return Joint 1 to original position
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

    # Return Joint 2 to original position
    server.sendAngles(0.0, -delta_theta, queue)
    queue.get()
    time.sleep(1.0)

    J = [
        [J_00, J_01],
        [J_10, J_11]
    ]

    print("Initial Jacobian estimated successfully:\n", J)
    return J


# ------------------------------------------
# Main visual servoing loop
# ------------------------------------------

def main():
    # # Set to '::' to accept IPv6 connections from USB tethering (fe80::...)
    host = "::"
    port = 9999

    print("Initializing Camera Tracker...")
    
    tracker = Tracker('g', 'r')
    time.sleep(2)

    print("Initializing Server on port", port)
    print("Waiting for EV3 client to connect...")
    server = Server(host, port)  
    queue = Queue()

    try:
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
        max_step_angle = 15.0  # Safety clamp for max angle per step

        while True:
            point = tracker.point
            goal = tracker.goal

            if point != (0, 0) and goal != (0, 0):

                # Convert points into column vectors
                p_curr = [
                    [float(point[0])],
                    [float(point[1])]
                ]

                g_curr = [
                    [float(goal[0])],
                    [float(goal[1])]
                ]

                # Calculate image-space error
                error = matrix_subtract(g_curr, p_curr)
                distance = vector_norm(error)

                # Target reached check
                if distance < error_threshold:
                    print("Target reached (Error: " + str(round(distance, 2)) + " px). Tracking...")
                    time.sleep(0.5)
                    continue

                # Motion update computation
                J_inv = pseudoinverse_2x2(J)

                if J_inv is None:
                    print("Warning: Jacobian is singular. Waiting...")
                    time.sleep(0.5)
                    continue

                dq = scalar_multiply(
                    Kp,
                    matrix_multiply(J_inv, error)
                )

                # Clamp angular steps for robot safety
                d_theta1 = clamp(dq[0][0], max_step_angle)
                d_theta2 = clamp(dq[1][0], max_step_angle)

                print("Tracking Target -> Base: " + str(round(d_theta1, 2)) + "°, Joint: " + str(round(d_theta2, 2)) + "°")

                # Send joint movement to EV3 brick
                server.sendAngles(d_theta1, d_theta2, queue)
                queue.get()  # Block until EV3 responds with "DONE"

                time.sleep(0.1)

                # Broyden Jacobian update
                new_point = tracker.point

                if new_point != (0, 0):

                    p_next = [
                        [float(new_point[0])],
                        [float(new_point[1])]
                    ]

                    dy = matrix_subtract(p_next, p_curr)
                    dq_actual = [[d_theta1], [d_theta2]]
                    dq_T = matrix_transpose(dq_actual)
                    dq_T_dq = matrix_multiply(dq_T, dq_actual)[0][0]

                    if dq_T_dq > 1e-6:
                        J_dq = matrix_multiply(J, dq_actual)
                        term1 = matrix_subtract(dy, J_dq)
                        numerator = matrix_multiply(term1, dq_T)

                        update = scalar_multiply(
                            alpha / dq_T_dq,
                            numerator
                        )

                        J = matrix_add(J, update)

            else:
                print("Waiting for both green and red dots to be visible...")
                time.sleep(0.5)

    except KeyboardInterrupt:
        print("\nShutting down Visual Servoing Loop...")

    finally:
        server.sendTermination()


if __name__ == "__main__":
    main()