# JohnnyBench

**A Probabilistic 7-DoF Robotic Arm for Tracking, Predicting, and Catching a Bouncing Ball in MATLAB/Simulink**

---

## Overview

**JohnnyBench** is a complete closed-loop probabilistic robotics simulation built in MATLAB, Simulink, and Simscape Multibody (`JohnyAndBall.slx`). A 7-DoF robotic manipulator carrying a catch basket tracks a flying ball from noisy 3D position measurements, predicts its future trajectory (including ground bounces), selects a safe rim-clearing interception point, and drives its seven geared DC motors via Nonlinear Model Predictive Control (NMPC) at **100 Hz** (`Ts = 0.01 s`).

![3D Ball & Basket Interception](images/interception_eval.png)

### Catch Demo

![JohnnyBench catch animation](images/JohnyAndBall.gif)
---

## System Architecture

The closed-loop simulation integrates six subsystems running at `10 ms`:

1. **Robot Plant (Simscape Multibody):** 7-DoF articulated arm (`robot_parts/*.stp`, `robot_tree.mat`) actuated by geared DC motors ($N = 100$) with electrical back-EMF damping and $\pm 48\text{ V}$ rails.
2. **Robot State Estimator (14-State UKF):** Estimates all 7 joint angles and 7 joint velocities $(\hat{q}, \hat{\dot{q}})$ from noisy encoder readings using a compiled MEX dynamics model (`manipulatorStateDT_mex`).
3. **Nonlinear MPC Controller (`controller.m`):** Computes bounded motor voltages ($\pm 48\text{ V}$) over a 5-step prediction horizon ($N_p = 5$, $N_c = 1$) while enforcing joint angle limits.
4. **Ball Plant & Hybrid Dynamics (`propagateBallHybrid.m`):** Models 3D free flight under gravity and ground bounces ($e = 0.80$).
5. **Ball State Estimator & Predictor (6-State UKF):** Filters noisy 3D ball position measurements ($\sigma = 10\text{ mm}$ per axis) to estimate $(\hat{p}, \hat{v})$ and rolls the hybrid model forward for **1.60 s** (160 steps).
6. **Catch Planner & Inverse Kinematics:** Evaluates the predicted trajectory against workspace bounds, reachability, and basket rim clearance ($h_{\text{rim}} = 56.7\text{ mm}$), locks the target $0.10\text{ s}$ before impact, and converts the 3D target into joint references via BFGS Inverse Kinematics.

---

## Key Simulation Results

| Subsystem | Metric | Result |
| :--- | :--- | ---: |
| **End-to-End Catch** | Catch time ($t_{\text{catch}}$) | **0.89 s** |
| | Ball-to-basket distance at catch | **4.2 mm** |
| | Basket-to-target tracking error at catch | **1.21 mm** |
| **Robot 14-State UKF** | Overall joint angle RMSE (7 joints) | **0.53 mrad** |
| | Overall joint velocity RMSE (7 joints) | **0.046 rad/s** |
| **Nonlinear MPC** | Cartesian basket move distance | **33.9 cm** |
| | Cartesian rise time / peak overshoot | **0.183 s / 11.94%** |
| | Settling margin before ball arrival | **118 ms** |
| **Ball 6-State UKF** | Raw sensor 3D position RMSE | **17.7 mm** |
| | Filtered 3D position RMSE (full flight / post-convergence) | **7.09 mm / 6.36 mm** |
| | Steady-state 3D velocity RMSE | **0.061 m/s** |

---

## Repository Structure

```text
JohnnyBench/
├── JohnyAndBall.slx                   # Main closed-loop Simulink / Simscape model
├── run_simulation.m                   # Unified launch script (params, MEX check, NMPC, Simulink)
├── system_parameters.m                # Robot, motor, ball, UKF, and planner parameters
├── controller.m                       # Nonlinear MPC configuration (nlmpc)
├── rebuild_mex.m                      # Compiles manipulatorStateDT & manipulatorJacDT MEX files
├── robot_tree.mat                     # rigidBodyTree kinematic/dynamic model
├── basket_point_cloud.mat             # Basket contact point cloud
├── robot_parts/                       # CAD STEP files (1.stp – 9.stp)
└── utilities/
    ├── robot/                         # Robot dynamics, Jacobians, and UKF measurement functions
    │   ├── manipulatorStateFcn.m      # Continuous-time 14-state robot dynamics
    │   ├── manipulatorStateDT.m       # Discrete-time RK4 state transition (compiled to MEX)
    │   ├── manipulatorJacDT.m         # Discrete-time state/input Jacobians (compiled to MEX)
    │   ├── manipulatorOutputFnc.m     # Joint angle measurement function
    │   ├── manipulatorOutputJac.m     # Measurement Jacobian
    │   └── myRobotFcn.m               # rigidBodyTree helper for code generation
    └── ball/                          # Ball hybrid flight/bounce dynamics & UKF functions
        ├── propagateBallHybrid.m      # Analytic 3D flight + floor bounce propagator (e = 0.80)
        ├── ballStateFcn.m             # 6-state ball UKF transition function
        └── ballMeasurementFcn.m       # 3D ball position measurement function
```

---

## Requirements

- **MATLAB & Simulink** (R2023b or newer recommended)
- **Simscape** & **Simscape Multibody**
- **Model Predictive Control Toolbox**
- **Control System Toolbox** (for Unscented Kalman Filter blocks)
- **Robotics System Toolbox** (for `rigidBodyTree` and IK)
- **MATLAB Coder** + a supported C/C++ compiler (for compiling `manipulatorStateDT_mex` and `manipulatorJacDT_mex`)

---

## Quick Start

1. **Clone the repository:**
   ```bash
   git clone https://github.com/hussein37156/JohnnyBench.git
   cd JohnnyBench
   ```

2. **Add utilities to the MATLAB path and load system parameters:**
   ```matlab
   addpath(genpath('utilities'));
   system_parameters
   ```

3. **Build the MEX codegen files (`manipulatorStateDT_mex` and `manipulatorJacDT_mex`) and configure the NMPC controller:**
   ```matlab
   rebuild_mex
   ```
   *(If the MEX files are already up to date, you only need to run `controller`.)*

4. **Launch the simulation:**
   ```matlab
   run_simulation
   ```
   This initializes the workspace, verifies the MEX codegen files, configures the NMPC controller, and opens `JohnyAndBall.slx` ready to run.

---

## Key References

1. H.-Y. Lai and H.-Y. Ke, *"Projectile flight trajectory and position estimation system based on stereo vision,"* Sensors and Materials, vol. 31, no. 11, pp. 3483–3493, 2019.
2. C. Cai, S. Kohli, and S. Liu, *"NMPC-based motion planning with adaptive weighting for dynamic object interception,"* arXiv:2511.15532, 2025.
3. D. Carneiro, F. Silva, and P. Georgieva, *"Robot anticipation learning system for ball catching,"* Robotics, vol. 10, no. 4, art. 113, 2021.
4. S. Thrun, W. Burgard, and D. Fox, *Probabilistic Robotics*, MIT Press, 2005.
