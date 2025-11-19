import numpy as np

class TimeDelayController:
    # Hsia-style Time Delay Control (TDC) for a 1-DOF joint
    def __init__(self, M_bar=0.05, Kp=100.0, Kd=20.0, dt=0.001):
       
        self.M_bar = M_bar
        self.Kp = Kp
        self.Kd = Kd
        self.dt = dt

        # Time-delay states
        self.prev_tau = 0.0
        self.prev_qdd = 0.0

    def reset(self):
       
        self.prev_tau = 0.0
        self.prev_qdd = 0.0

    def control(self, t, q, qd, qdot, qdot_d, qddot_d):
        
        # Tracking errors
        e = qd - q
        edot = qdot_d - qdot

        # Auxiliary linear control (desired acceleration)
        u_h = qddot_d + self.Kd * edot + self.Kp * e

        # Time Delay Control law
        tau = self.M_bar * u_h + (self.prev_tau - self.M_bar * self.prev_qdd)

        # Store tau for next time step (qdd will be updated externally)
        self.prev_tau = tau
        return tau

    def update_prev_qdd(self, qdd):
        self.prev_qdd = qdd


class PDController:
    def __init__(self, Kp=100.0, Kd=20.0):
        self.Kp = Kp
        self.Kd = Kd

    def reset(self):
        pass

    def control(self, t, q, qd, qdot, qdot_d, qddot_d):
        e = qd - q
        edot = qdot_d - qdot
        tau = self.Kp * e + self.Kd * edot
        return tau

    def update_prev_qdd(self, qdd):
        pass
