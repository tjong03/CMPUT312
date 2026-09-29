import math
import numpy as np


#tells us where the effectur currently is
def forward_kinematics(L1, L2, a1, a2):
    x = L1 * math.cos(a1) + L2 * math.cos(a1 + a2)
    y = L2 * math.sin(a2) + L2 * math.sin(a1 + a2)
    return [x, y]

def jacobian(L1, L1, a1, a2):
    J11 = -L1 * math.sin(a1) - L2 * math.sin(a1 + a2)
    J12 = -L2 * math.sin(a1 + a2)
    J21 = L1 * math.cos(a1) + L2 * math.cos(a1 + a2)
    J22 = L2 * math.cos(a1 + a2)
    return [[J11, J12], [J21, J22]]

# J * dr = W - f(r)
# W is the desired posistion.
def numerical_solution(W, L1, L2, a1, a2):
    guess = np.array([10.0, 10.0])
    while True:
        current = forward_kinematics(L1, L2, a1, a2)
        err = W - current
        J = Jacobian(L1, L2, guess[0], guess[1])

        dr = np.linalg.solve(J, err)

        guess = guess + dr
        if(np.linalg.norm(err) < TOLERANCE):
            return guess