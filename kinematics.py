"""
kinematics.py - forward and inverse kinematics for the 2-link planar arm.

This is the same math as class (AIMA 26.5.1, the 2-link arm):
  joint angles (theta1, theta2)  --FK-->  where the hand is (x, y)
  where we want the hand (x, y)  --IK-->  which joint angles get it there

The arm lies flat over the counter (seen from above), with the shoulder at (0, 0).
"""
import math

L1 = 0.45   # upper arm length in metres (shoulder -> elbow)
L2 = 0.35   # forearm length in metres   (elbow -> hand / cup)


def forward_kinematics(theta1, theta2):
    """Return (elbow_xy, hand_xy) for the given joint angles (radians).

    elbow = L1 * (cos t1, sin t1)
    hand  = elbow + L2 * (cos(t1 + t2), sin(t1 + t2))
    (This is what you get by multiplying the two homogeneous transforms 0T1 * 1T2.)
    """
    ex = L1 * math.cos(theta1)
    ey = L1 * math.sin(theta1)
    hx = ex + L2 * math.cos(theta1 + theta2)
    hy = ey + L2 * math.sin(theta1 + theta2)
    return (ex, ey), (hx, hy)


def inverse_kinematics(x, y):
    """Return a list of (theta1, theta2) that put the hand at (x, y).

    Like the IK table from class:
      - 2 answers (elbow-up and elbow-down) for most reachable points
      - 1 answer when the arm is fully stretched
      - 0 answers when the point is too far (or too close) to reach
    """
    d2 = x * x + y * y
    # Law of cosines gives cos(theta2)
    c2 = (d2 - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    if c2 < -1 - 1e-9 or c2 > 1 + 1e-9:
        return []                       # out of reach
    c2 = max(-1.0, min(1.0, c2))
    solutions = []
    for s2 in (math.sqrt(1 - c2 * c2), -math.sqrt(1 - c2 * c2)):
        theta2 = math.atan2(s2, c2)
        theta1 = math.atan2(y, x) - math.atan2(L2 * s2, L1 + L2 * c2)
        theta1 = wrap_angle(theta1)
        if not any(abs(theta1 - a) < 1e-9 and abs(theta2 - b) < 1e-9 for a, b in solutions):
            solutions.append((theta1, theta2))
    return solutions


def wrap_angle(a):
    """Bring any angle into the range [-pi, pi)."""
    return (a + math.pi) % (2 * math.pi) - math.pi


if __name__ == "__main__":
    # Quick self-check you can run:  python kinematics.py
    for q in [(0.0, 0.0), (math.pi / 2, 0.0), (0.3, 1.2)]:
        _, hand = forward_kinematics(*q)
        back = inverse_kinematics(*hand)
        print(f"angles {q} -> hand {tuple(round(v, 3) for v in hand)} -> IK gives "
              f"{[tuple(round(v, 3) for v in s) for s in back]}")
