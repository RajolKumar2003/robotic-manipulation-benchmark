import numpy as np
from src.kinematics import forward_kinematics, inverse_kinematics

def test_inverse_forward_round_trip():
    target = np.array([0.55, 0.20])
    assert np.allclose(forward_kinematics(*inverse_kinematics(*target)), target, atol=1e-7)
