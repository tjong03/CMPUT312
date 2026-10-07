import math
#import numpy as np

TOLERANCE = 0.01
#tells us where the effectur currently is
def forward_kinematics(L1, L2, a1, a2):
    x = L1 * math.sin(a1) + L2 * math.sin(a1 + a2)
    y = L1 * math.cos(a1) + L2 * math.cos(a1 + a2)
    return [x, y]

def Jacobian(L1, L2, a1, a2):
    return [
        [L1 * math.cos(a1) + L2 * math.cos(a1 + a2),  L2 * math.cos(a1 + a2)],
        [-L1 * math.sin(a1) - L2 * math.sin(a1 + a2), -L2 * math.sin(a1 + a2)],
    ]

def Jacobian_inverse(L1, L2, a1, a2):
    J = Jacobian(L1, L2, a1, a2)
    det = J[0][0] * J[1][1] - J[0][1] * J[1][0]
    if abs(det) < 1e-9:
        raise ValueError("Singular Jacobian (arm fully straight or folded)")
    return [
        [ J[1][1] / det, -J[0][1] / det],
        [-J[1][0] / det,  J[0][0] / det],
    ]

# J * dr = W - f(r)
# W is the desired posistion.
def numerical_solution(W, L1, L2, guess, max_iter=100):
    a1, a2 = guess
    for _ in range(max_iter):
        x, y = forward_kinematics(L1, L2, a1, a2)
        err = (W[0] - x, W[1] - y)
        if math.hypot(err[0], err[1]) < TOLERANCE:
            return [a1, a2]
        inv = Jacobian_inverse(L1, L2, a1, a2)
        a1 += inv[0][0] * err[0] + inv[0][1] * err[1]
        a2 += inv[1][0] * err[0] + inv[1][1] * err[1]
    raise ValueError("Newton's method did not converge")


def inverse_kinematics(L1, L2, x, y, elbow=1):
    D = (x ** 2 + y ** 2 - L1 ** 2 - L2 ** 2) / (2 * L1 * L2)
    if abs(D) > 1:
        raise ValueError("Target out of reach")
    a2 = elbow * math.acos(D)
    a1 = math.atan2(x, y) - math.atan2(L2 * math.sin(a2), L1 + L2 * math.cos(a2))
    return [a1, a2]
