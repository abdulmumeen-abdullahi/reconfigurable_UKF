# Reconfigurable N-DOF UKF State Estimation Architecture

[![ROS 2](https://img.shields.io/badge/ROS_2-Compatible-22314E?logo=ros)](https://docs.ros.org/)
[![Python 3](https://img.shields.io/badge/Python-3.x-3776AB?logo=python)](https://www.python.org/)
[![License](https://img.shields.io/badge/License-All_Rights_Reserved-red.svg)](LICENSE)

> **⚠️ Academic Embargo Notice**
> The core mathematical formulations, adaptive covariance mechanisms, and quantitative benchmark results associated with this architecture are currently under peer review. Full algorithmic details and evaluation metrics will be updated upon publication.

## Overview
`ukf_dt_sync` is a generalized, hardware-agnostic ROS 2 package providing a reconfigurable Unscented Kalman Filter (UKF) framework for robotic joint state estimation. Designed to handle severe observation latency in distributed or computationally bound systems, the architecture dynamically scales to any $N$-Degree of Freedom (N-DOF) robotic manipulator without requiring source code modifications.

By abstracting the kinematic and dynamic properties into configurable parameters, this package serves as a pure state-estimation backend capable of interfacing with diverse physical hardware or simulation testbeds.

## Core Features
* **$N$-DOF Generalization:** Dynamically scales the state vector and covariance matrices based on a single configuration parameter, eliminating hardcoded joint constraints.
* **Latency Compensation:** Integrates delayed sensory feedback with predictive forward-modeling to estimate real-time joint states.
* **Hardware-Agnostic Abstraction:** Completely decoupled from specific robot URDFs or hardware drivers.
* **Decoupled Data Logging:** Automatically manages experimental data storage outside the active Git workspace to maintain repository integrity.
- **Real-Time Covariance Propagation:** Extrapolates state covariance alongside joint predictions using a damped velocity-ramp Jacobian (`F_ext`, `Q_ext`) and publishes the joint-position covariance matrix on `/ukf_cov` for downstream task-space uncertainty fusion.


## Node Architecture
The package is composed of several decoupled ROS 2 nodes, orchestrating the estimation pipeline:

1. **`trajectory_executor`**: Generates and commands reference joint trajectories for the $N$-DOF system.
2. **`injector`**: A synthetic delay induction node utilized for benchmarking filter robustness against network latency.
3. **`ukf_predictor`**: The primary ROS 2 estimation node wrapping the core `ukf.py` mathematical engine. It fuses delayed joint-position measurements with buffered controller reference velocities (`JointTrajectoryControllerState`), forward-predicts real-time position and velocity estimates (`/predicted_joint_states`), propagates extrapolated position covariance (`/ukf_cov`), and outputs Normalized Innovation Squared (NIS) consistency metrics (`/ukf_nis`).
4. **`data_logger`**: A `/clock`-synchronized benchmarking node sampling ground-truth, delayed baseline, and UKF-predicted joint states at 10 Hz over `duration_s`. It records `Profile`, `Scenario`, `Delay_ms`, and `Seed` metadata alongside per-joint RMSE, MAE, and $\chi^2$ NIS consistency metrics into `UKF_pred_results.csv`, `UKF_nis_results.csv`, and `timeseries/<scenario>_s<seed>.csv`.


## Installation

### Prerequisites
* ROS 2 (Jazzy)
* Python 3.x
* `numpy`, `scipy`, `pandas`

### Build Instructions
#### - Create the workspace and Clone the repository
```bash
mkdir -p reconfigurable_ukf_ws/src
cd reconfigurable_ukf_ws/src
git clone https://github.com/abdulmumeen-abdullahi/reconfigurable_UKF.git
cd ..
```

Ensure this repository is cloned into the `src/` directory of your ROS 2 workspace.

#### - Build the ROS 2 package

```bash
colcon build --symlink-install
source install/setup.bash
```

#### - Usage
The entire estimation pipeline is brought up using the provided composition launch file.

```bash
ros2 launch ukf_dt_sync ukf_pipeline.launch.py
```

(Note: To run full physical or simulated experiments, this package must be launched in tandem with a robot-specific testbed repository containing the URDF and hardware controllers).

## Configuration
Before launching, configure `config/default_config.yaml` (or pass a custom YAML file) for your manipulator and evaluation scenario:

| Parameter | Description |
| :--- | :--- |
| `dof` | Number of manipulator joints ($N$, configured to `6` for UR5 in `husky-ur5-sync`). |
| `joint_names` | Ordered list of $N$ joint names matching `/joint_states`. |
| `controller_action_topic` | `FollowJointTrajectory` action server topic for arm trajectory execution (set to `/ur_arm_controller/follow_joint_trajectory` for UR5). |
| `controller_state_topic` | Topic publishing `JointTrajectoryControllerState` reference velocities for the UKF control-aware process model (set to `/ur_arm_controller/controller_state` for UR5). |
| `duration_s` | Simulation-clock (`/clock`) trial duration in seconds (default `140.0` for mobile manipulator missions). |
| `profile` / `scenario` / `seed` | Delay profile (`constant`, `jitter`, `burst`), scenario label, and random seed logged to result CSVs. |
| `results_output_dir` | Local directory path where aggregated CSVs and `timeseries/` logs are exported. |

## Companion Testbed & Experimental Results (`husky-ur5-sync` Branch)
This branch (`v0.2.0-husky-ur5`) extends `ukf_dt_sync` with extrapolated covariance publishing (`/ukf_cov`) and simulation-time scenario logging for coupled mobile-manipulator (Clearpath Husky + 6-DOF UR5) digital-twin synchronization experiments.
