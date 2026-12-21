# Furuta Pendulum — Digital State-Space Control 

Real-time modeling, simulation, and stabilization of an experimental **Rotary Inverted (Furuta) Pendulum** implemented on an **Arduino Mega** for the *Applied Digital Control* course at the Hellenic Mediterranean University (HMU).

> **Authors:** Georgios Basiadakis, Nikolaos Mitsopoulos, Ioannis Bozios  
> **Supervisor:** Dr. Michalis Sfakiotakis

## 📌 Overview
The Furuta pendulum is a classic nonlinear, underactuated, and inherently unstable benchmark in control theory (2 degrees of freedom, 1 DC motor actuator). This project covers the full pipeline from physical system identification to discrete-time hardware implementation, with the primary goal of stabilizing the pendulum in the upright unstable equilibrium (α = 180°) while also actively damping the downward equilibrium (α = 0°).

## 🔧 Key Engineering Steps
- **DC Motor System Identification:** Experimental estimation of electrical and mechanical parameters ($R$, $K_t$, $K_e$, $J_m$, $b_m$) via open-loop step response testing of a Bühler DC motor, validated against theoretical transfer functions.
- **Dynamic Modeling (Euler-Lagrange):** Derivation of the full nonlinear equations of motion incorporating inertia coupling, Coriolis/centrifugal forces, and gravity.
- **Linearization & State-Space Analysis:** Jacobian linearization around both equilibria (0° and 180°), followed by controllability ($\text{rank}(R)=4$) and observability ($\text{rank}(O)=4$) verification.
- **Controller Design (Pole Placement):** Full-state feedback gain calculation ($u = -Kx$) via Ackermann's formula (`acker()` in MATLAB) with desired poles at $p = [-2.8 \pm 2.8566i, -25, -25]$.
- **Simulation Validation (MATLAB):** Closed-loop response testing from a 0.25 rad (~15°) initial disturbance, achieving stabilization in ~1.5 s with peak torque well within actuator limits (~0.042 Nm at 180°, ~0.014 Nm at 0°).
- **Digital Implementation (Arduino Mega):** Discretization using Zero-Order Hold (ZOH), optical encoder position reading, angular velocity estimation, and real-time closed-loop control execution.

## 🛠️ Tech Stack
`MATLAB` • `Arduino Mega (C/C++)` • `State-Space Control` • `Pole Placement` • `Euler-Lagrange Dynamics`
