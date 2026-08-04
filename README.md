# Crazyflie-digital-twin
# Crazyflie-Class Quadrotor Simulator

A modular MATLAB simulator for Crazyflie-class and small X-frame quadrotors. The simulator models nonlinear 6-DoF rigid-body dynamics, motor mixing, actuator lag, cascaded position-attitude control, onboard sensor measurements, sensor noise and bias, state estimation, Kalman filtering, and waypoint-based trajectory tracking.

The goal of this project is to provide a lightweight simulation environment for testing quadrotor control, estimation, and trajectory-following algorithms before moving to hardware.

The primary features of this project include 
- X-frame motor mixing
- Motor lag and thrust saturation
- IMU, range sensor, and optical-flow sensor models
- Sensor noise and bias modeling
- Complementary attitude estimation
- Range and optical-flow-based position/velocity estimation
- Multi-waypoint trajectory generation
- 3D plotting and animation export

## Project Structure

```text
.
├── main.m                  # Main simulation loop
├── fcn_params.m             # Vehicle, controller, sensor, estimator, and trajectory parameters
├── fcn_dynamics.m           # Nonlinear translational and rotational dynamics
├── fcn_controller.m         # Cascaded position-attitude controller
├── fcn_motor_mixing.m       # X-frame motor mixing
├── fcn_motor_lag.m          # Motor actuator lag model
├── fcn_trajectory.m         # Waypoint trajectory generator
├── fcn_sensors.m            # Sensor simulation
├── fcn_estimator.m          # State estimation and Kalman filtering
├── fcn_histories.m          # Simulation data storage
├── fcn_plots.m              # Plotting utilities
├── fcn_animation.m          # 3D animation and video export
├── fcn_diagnostics.m        # Simulation performance diagnostics
└── integrate_state.m        # State integration
