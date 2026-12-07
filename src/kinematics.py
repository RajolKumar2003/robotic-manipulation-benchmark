import numpy as np

L1, L2 = 0.45, 0.35

def forward_kinematics(q1, q2, l1=L1, l2=L2):
    return np.array([l1*np.cos(q1)+l2*np.cos(q1+q2),
                     l1*np.sin(q1)+l2*np.sin(q1+q2)], dtype=float)

def inverse_kinematics(x, y, elbow=1, l1=L1, l2=L2):
    """Analytical inverse kinematics for a planar 2R arm."""
    if elbow not in (-1, 1):
        raise ValueError("elbow must be +1 or -1")
    c2 = (x*x+y*y-l1*l1-l2*l2)/(2*l1*l2)
    if c2 < -1-1e-9 or c2 > 1+1e-9:
        raise ValueError("Target is outside the arm workspace")
    c2 = float(np.clip(c2, -1, 1))
    q2 = elbow*np.arccos(c2)
    q1 = np.arctan2(y, x)-np.arctan2(l2*np.sin(q2), l1+l2*np.cos(q2))
    return np.array([q1, q2])
