import numpy as np
import matplotlib.pyplot as plt

from robot_model import SingleJointRobot
from controllers import TimeDelayController, PDController
from trajectory import sinusoid_trajectory


def simulate(robot, controller, t_final=10.0, dt=0.001):
    
    n_steps = int(t_final / dt)
    ts = np.linspace(0.0, t_final, n_steps, endpoint=False)

    q_log = np.zeros(n_steps)
    qdot_log = np.zeros(n_steps)
    qd_log = np.zeros(n_steps)
    tau_log = np.zeros(n_steps)
    e_log = np.zeros(n_steps)

    controller.reset()
    robot.reset()

    # For TDC, initialize previous acceleration to 0
    if hasattr(controller, "update_prev_qdd"):
        controller.update_prev_qdd(0.0)

    for k, t in enumerate(ts):
        qd, qdot_d, qddot_d = sinusoid_trajectory(t)
        q = robot.q
        qdot = robot.qd
        tau = controller.control(t, q, qd, qdot, qdot_d, qddot_d)

        q, qdot, qdd = robot.step(tau, dt)
        if hasattr(controller, "update_prev_qdd"):
            controller.update_prev_qdd(qdd)

        q_log[k] = q
        qdot_log[k] = qdot
        qd_log[k] = qd
        tau_log[k] = tau
        e_log[k] = qd - q

    results = {
        "t": ts,
        "q": q_log,
        "qdot": qdot_log,
        "qd": qd_log,
        "tau": tau_log,
        "e": e_log,
    }
    return results


def main():
    dt = 0.001
    t_final = 8.0

    # True robot inertia is 0.08, but controller assumes 0.05 (model uncertainty)
    robot_for_tdc = SingleJointRobot(J=0.08)
    robot_for_pd  = SingleJointRobot(J=0.08)

    # Same error dynamics for both controllers
    Kp = 150.0
    Kd = 30.0

    # TDC uses M_bar (approximate inertia)
    tdc = TimeDelayController(M_bar=0.05, Kp=Kp, Kd=Kd, dt=dt)
    pd  = PDController(Kp=Kp, Kd=Kd)

    # Run simulations
    res_tdc = simulate(robot_for_tdc, tdc, t_final=t_final, dt=dt)
    res_pd  = simulate(robot_for_pd,  pd,  t_final=t_final, dt=dt)

    t = res_tdc["t"]

    # 1) Joint position tracking
    plt.figure()
    plt.title("Joint Position Tracking")
    plt.plot(t, res_tdc["qd"], label="Desired q_d")
    plt.plot(t, res_tdc["q"],  label="TDC q")
    plt.plot(t, res_pd["q"],   label="PD q", linestyle="--")
    plt.xlabel("Time [s]")
    plt.ylabel("Position [rad]")
    plt.legend()
    plt.grid(True)

    # 2) Tracking error
    plt.figure()
    plt.title("Tracking Error e(t) = q_d - q")
    plt.plot(t, res_tdc["e"], label="TDC error")
    plt.plot(t, res_pd["e"],  label="PD error", linestyle="--")
    plt.xlabel("Time [s]")
    plt.ylabel("Error [rad]")
    plt.legend()
    plt.grid(True)

    # 3) Control torque
    plt.figure()
    plt.title("Control Torque")
    plt.plot(t, res_tdc["tau"], label="TDC tau")
    plt.plot(t, res_pd["tau"],  label="PD tau", linestyle="--")
    plt.xlabel("Time [s]")
    plt.ylabel("Torque [Nm]")
    plt.legend()
    plt.grid(True)

    plt.show()


if __name__ == "__main__":
    main()
