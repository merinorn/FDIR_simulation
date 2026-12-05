# F1 Active Aero / Control-Surface FDIR Simulation

A Python simulation demonstrating **Fault Detection, Isolation, and Recovery (FDIR)** for a movable aerodynamic control surface (such as an F1 DRS / Active Aero wing flap or an aircraft aileron) experiencing mid-maneuver sensor drift.

## Problem Statement
In both Formula 1 and aerospace engineering, movable aerodynamic surfaces rely on position sensors to hold exact deflection angles. If a position sensor begins to drift due to heat, vibration, or hardware degradation, the feedback controller will trust the faulty reading and drive the physical flap into an unsafe position—causing sudden downforce loss or aerodynamic instability.

This project implements a **residual-based FDIR system** using a lightweight mathematical observer (Digital Twin) to detect sensor drift in real time and switch to a safe fallback controller.

## System Architecture
The simulation runs a discrete-time control loop (`dt = 0.05s`) with four core components:
* **Plant (Control Surface):** A simplified wing flap commanded to hold a `20°` target angle.
* **Controller:** A Proportional (`P`) controller (`Kp = 1.5`) driving the actuator speed based on position error.
* **Fault Injection:** A linear sensor drift (`+2.0°/sec`) injected at `t = 5.0s`.
* **Observer & Residual Detector:** A parallel mathematical model predicts the expected flap angle from commanded speeds. The system continuously computes:
  $$\text{Residual} = |\text{Sensor Reading} - \text{Predicted Angle}|$$
  Once the residual exceeds the safety threshold, the controller isolates the faulty sensor and switches feedback to the observer (`predicted_angle`).

## Results & Engineering Trade-offs

### 1. Successful Recovery (`Threshold = 2.0°`)
![FDIR Recovery](fdir_recovery.png)
* **t = 0s – 5s:** The flap reaches `20°` smoothly; sensor and observer agree (`Residual = 0°`).
* **t = 5s – 6s:** Sensor drift begins. The controller initially pulls the real flap downward to compensate for the falsely high reading.
* **t = 6s:** The residual crosses `2.0°`. FDIR triggers, cuts off the drifting sensor, and recovers the flap back to `20°`.

### 2. Trade-off Analysis: Threshold Too High (`Threshold = 10.0°`)
![Threshold Too High](threshold_failure.png)
* Raising the threshold to `10.0°` delays detection past the `10.0s` simulation window (residual reaches `9.9°` at `t = 9.95s`).
* Because FDIR never triggers in time, the physical flap is driven down to `~11°`, demonstrating the core FDIR trade-off: **thresholds set too low risk false alarms from noise, while thresholds set too high react too late to prevent failure.**

## Assumptions & Simplifications
* **Idealized Actuator:** Ignores mechanical inertia, aerodynamic drag loads, and actuator saturation limits.
* **Noiseless Baseline:** Assumes clean sensor readings prior to fault injection to isolate drift behavior.
* **Perfect Observer:** Assumes the mathematical model matches the physical plant without modeling error.

## How to Run
1. Install dependencies:
   ```bash
   pip install matplotlib
