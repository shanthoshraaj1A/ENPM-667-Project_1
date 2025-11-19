# ENPM667 – Project 1  
# Time Delay Control (TDC) Simulation  
# How to Run It, and What It Produces

This repository contains the full simulation and code implementation used to evaluate **Time Delay Control (TDC)** for a nonlinear robotic joint system as part of **Project 1 for ENPM667 (Control of Robotic Systems)**.

The goal of this project is to:
- implement the TDC algorithm described in the selected and approved journal paper,
- simulate its performance on a nonlinear robotic joint,
- compare it against a baseline PD controller,
- and analyze robustness, tracking accuracy, and control effort.

All simulation plots (Fig. 9, Fig. 10, Fig. 11) in the report are generated using the code described here.

# HOW THE SIMULATION WORKS (FULL EXPLANATION)

This simulation demonstrates the behavior of **Time Delay Control (TDC)** on a nonlinear robotic joint.

### ✔ The Robotic Joint Model
Implemented in `robot_model.py`.  
The dynamics are:
\[
J\ddot{q} = \tau - \left(mgl\sin(q) + b\dot{q} + F_c\,\mathrm{sgn}(\dot{q})\right)
\]

The model includes:
- true inertia mismatch  
- gravity  
- viscous friction  
- Coulomb friction  

These effects create **nonlinear dynamics and uncertainty**, exactly the conditions where TDC excels.


###  The Time Delay Controller (TDC)
Implemented in `controllers.py`.

Based on the modified review paper, TDC uses:
- PD-like error shaping  
- Time Delay Estimation (TDE) to estimate unknown dynamics  
- Approximate inertia \( \bar{M} \) to generate the torque command  

The implemented equations are:

\[
u_h(t)=\ddot{q}_d + K_D(\dot{q}_d - \dot{q}) + K_P(q_d - q)
\]

\[
\hat{N}(t)=\tau(t-L) - \bar{M}\ddot{q}(t-L)
\]

\[
\tau(t)=\bar{M}u_h(t) + \tau(t-L) - \bar{M}\ddot{q}(t-L)
\]

This gives TDC two major advantages:
- **Model-independent disturbance rejection**  
- **Robust performance with uncertain dynamics**  


# PD Controller (Baseline)
Also in `controllers.py`.

Standard control law:
\[
\tau = K_P(q_d - q) + K_D (\dot{q}_d - \dot{q})
\]

PD is included to clearly show:
- TDC’s better tracking,
- smoother torque,
- robustness against friction & gravity.

# Trajectory Generation
Implemented in `trajectory.py`.

The desired trajectory is:
\[
q_d(t)=0.5\sin(2\pi \cdot 0.25 t)
\]
This gives a smooth test signal with dynamic motion.


# Main Simulation Script
Located in `run_tdc_simulation.py`.

This file:
- runs both TDC and PD controllers,
- simulates the robot for 8 seconds,
- logs position, velocity, error, and torque,
- generates:
  - Fig. 9: Position Tracking  
  - Fig. 10: Tracking Error  
  - Fig. 11: Control Torque  

All plots are identical to those used in your report.


#  INSTALLATION INSTRUCTIONS

#  Install Python
Use Python 3.8 or higher.

#  Install Required Libraries

Run this command:

```bash
pip install numpy matplotlib

# HOW TO RUN THE CODE
Step 1 — Navigate to the simulation folder
cd simulation_code

Step 2 — Run the main simulation script
python run_tdc_simulation.py

Step 3 — View the plots

The following plots will appear:

Fig. 9: Joint Position Tracking

Fig. 10: Tracking Error vs Time

Fig. 11: Control Torque vs Time

They will be automatically saved under:

../figures/


if you choose to enable saving inside the script.

 5. EXPECTED OUTPUTS (WHAT YOU WILL SEE)
 Figure 9 – Position Tracking (TDC vs PD)

TDC almost overlaps with desired trajectory

PD lags behind with higher error

 Figure 10 – Tracking Error

TDC error quickly converges to near zero

PD error oscillates and is significantly larger

 Figure 11 – Control Torque

TDC torque is smooth, stable, low magnitude

PD torque is noisy and high magnitude

These results match the theoretical findings discussed in the modified review paper.

# HOW TO MODIFY PARAMETERS

Inside controllers.py, you can tune:

Kp = 150.0
Kd = 30.0
M_bar = 0.05


Inside run_tdc_simulation.py, you can modify:

t_final = 8.0
dt = 0.001
amplitude = 0.5
frequency = 0.25


Inside robot_model.py, modify plant parameters:

J = 0.08
b = 0.02
Fc = 0.05


This allows you to test:

robustness

noise sensitivity

performance under model mismatch

# AUTHOR & COURSE DETAILS

Author:
Shanthosh Raaj Mohanram Mageswari

Course:
ENPM667 – Control of Robotic Systems

Project:
Project 1 – Robust Control of Robot Manipulators using TDC


