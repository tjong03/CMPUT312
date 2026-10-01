import math
import numpy as np

TOLERANCE = 0.1
#tells us where the effectur currently is
def forward_kinematics(L1, L2, a1, a2):
    x = L1 * math.cos(a1) + L2 * math.cos(a1 + a2)
    y = L1 * math.sin(a1) + L2 * math.sin(a1 + a2)
    return [x, y]

def Jacobian(L1, L2, a1, a2):
    J11 = -L1 * math.sin(a1) - L2 * math.sin(a1 + a2)
    J12 = -L2 * math.sin(a1 + a2)
    J21 = L1 * math.cos(a1) + L2 * math.cos(a1 + a2)
    J22 = L2 * math.cos(a1 + a2)
    return [[J11, J12], [J21, J22]]

def Jacobian_inverse(L1, L2, a1, a2):
    J = Jacobian(L1, L2, a1, a2)
    det = J[0][0] * J[1][1] - J[0][1] * J[1][0]
    d11 = J[1][1] / det
    d12 = -1 * J[0][1] / det
    d21 = -1 * J[1][0] / det
    d22 = J[0][0] / det

    return [
        [d11, d12],
        [d21, d22]
    ]

# J * dr = W - f(r)
# W is the desired posistion.
def numerical_solution(W, L1, L2):
    guess = [10.0, 10.0]
    while True:
        current = forward_kinematics(L1, L2, guess[0], guess[1])
        err = [W[0] - current[0], W[1] - current[1]]
        inverse = Jacobian_inverse(L1, L2, guess[0], guess[1])

        guess[0] += err[0] * inverse[0][0] + err[1] * inverse[0][1]
        guess[1] += err[0] * inverse[1][0] + err[1] * inverse[1][1]

        e = math.sqrt((err[0] ** 2) + (err[1] ** 2))
        if(e < TOLERANCE):
            return guess


def inverse_kinematics(L1, L2, x, y):
    numerator = x ** 2 + y ** 2 - L1 ** 2 - L2 ** 2
    denom = 2 * L1 * L2
    D = numerator / denom
    a2 = math.acos(D)

    K = math.atan2(x, y)
    M = math.atan2(
        L2 * math.sin(a2),
        L1 + L2 * math.cos(a2)
    )
    a1 = K - M
    return [a1, a2]


