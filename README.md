# UAV Hybrid SMC and H-Infinity Controller

## Overview
This project implements a Hybrid Sliding Mode Control (SMC) and H-Infinity control strategy for UAV heading and attitude control.

The objective is to improve:
- Robustness against disturbances
- Tracking performance
- Stability under uncertainties
- Control accuracy compared to conventional controllers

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

Rishabh Choubey

M.Tech Student
Embedded Systems and Control
