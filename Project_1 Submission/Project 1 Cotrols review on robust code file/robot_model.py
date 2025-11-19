import numpy as np

class SingleJointRobot:
    # Simple 1-DOF rotary joint robot with gravity and friction 
    def __init__(self, J=0.08, m=1.0, l=0.3, b=0.02, Fc=0.05, g=9.81):
    
        self.J = J
        self.m = m
        self.l = l
        self.b = b
        self.Fc = Fc
        self.g = g
        self.reset()

    def reset(self, q0=0.0, qd0=0.0):
       
        self.q = float(q0)
        self.qd = float(qd0)

    def dynamics(self, tau):
       
        gravity = self.m * self.g * self.l * np.sin(self.q)

        # Smooth sign approximation to avoid chattering at qdot ≈ 0
        sign_qd = np.tanh(100.0 * self.qd)
        friction = self.b * self.qd + self.Fc * sign_qd

        qdd = (tau - friction - gravity) / self.J
        return qdd

    def step(self, tau, dt):
       
        qdd = self.dynamics(tau)
        self.qd += qdd * dt
        self.q  += self.qd * dt
        return self.q, self.qd, qdd
