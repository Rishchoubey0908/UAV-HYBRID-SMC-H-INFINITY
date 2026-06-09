# UAV Hybrid SMC and H-Infinity Controller

## Overview
The plots demonstrate perfect tracking convergence. At t=4sec to t=6sec , when the severe wind gust hits the UAV, the H-infinity compensator suppresses the energy boundary layer, causing only a negligible transient deviation in the sliding surface , while the Super-Twisting algorithm ensures zero steady-state tracking error without any high-frequency chattering.

## Features
- Sliding Mode Controller (SMC)
- H-Infinity Robust Control
- UAV Heading Control
- MATLAB Implementation
- Simulation-Based Validation

## Project Structure

- `uav_simulation_main.m` : Main simulation file
- Controller implementation and UAV dynamics
- Performance evaluation and analysis

## Tools Used

- MATLAB
- Control System Design
- Robust Control Techniques
- UAV Flight Dynamics

## Control Strategy

The controller combines:

1. Sliding Mode Control (SMC)
   - Robust against model uncertainties
   - Fast error convergence

2. H-Infinity Control
   - Disturbance rejection
   - Improved robustness

The hybrid approach aims to exploit the advantages of both methods.

## Future Work

- Real-time implementation on STM32
- Integration with ROS 2
- Hardware-in-the-loop testing
- Autonomous drone flight validation

## Author

Rishabh

M.Tech (control system)
