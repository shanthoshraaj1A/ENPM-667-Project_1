import numpy as np

def sinusoid_trajectory(t, amplitude=0.5, freq=0.25):
    
    omega = 2.0 * np.pi * freq
    qd = amplitude * np.sin(omega * t)
    qdot_d = amplitude * omega * np.cos(omega * t)
    qddot_d = - amplitude * omega**2 * np.sin(omega * t)
    return qd, qdot_d, qddot_d
