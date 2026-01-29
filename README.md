# Local Planner and Collision Avoidance for Autonomous Driving

This repository contains the development of a **Local Planner** and **Collision Avoidance** system for autonomous vehicles, designed to navigate complex urban intersections and avoid dynamic obstacles. The project was developed as part of the **Automation and Control in Autonomous Vehicles** course at **Politecnico di Milano**.

## Project Objective
The goal is to design a robust local planning architecture capable of generating safe and feasible trajectories in real-time. The system manages both **lateral planning** (for obstacle avoidance within lane constraints) and **longitudinal planning** (speed profiling based on road curvature and safety constraints).

## System Demonstration
To visualize the planner's performance across various intersection and avoidance scenarios, please refer to the presentation video:

[**Watch the Project Presentation Video**](https://youtu.be/V00cohT1cQ0)

---

## System Architecture
The system follows a modular architecture where a Global Plan is refined into a local trajectory based on the current environment state.

### 1. Perception and Environment
The simulation environment is built using the **MATLAB Automated Driving Toolbox**. The system currently operates on an **ideal Perception Layer**, assuming perfect information regarding the position and velocity of all actors in the scenario with zero latency or noise.

### 2. Local Planning Logic
The Local Planner operates on a **receding horizon** (typically 25 meters), updating the trajectory at every sample time.
* **Candidate Generation**: The system generates a set of candidate paths (children) by applying transverse offsets to the Global Plan waypoints.
* **Collision Masking**: Two distinct feasibility masks are calculated to evaluate candidates:
    * **Optimistic Mask**: Predicts obstacle movement assuming the ego vehicle accelerate at maximum longitudinal acceleration.
    * **Conservative Mask**: Predicts obstacle movement assuming the ego vehicle follows the global plan with a maximum lateral acceleration equal to 60% of the maximum lateral acceleration.
* **Optimal Path Selection**: A cost-based graph search selects the best path by balancing distance from the global plan, yaw variation (smoothness), and consistency with the previous iteration.



### 3. Longitudinal Control (Speed Profiling)
The speed profile is generated using a forward-backward integration approach:
* **Curvature Constraints**: Maximum speed is limited by lateral acceleration limits ($a_{y,max}$) relative to path curvature.
* **Friction Ellipse**: Longitudinal acceleration is dynamically limited based on the instantaneous lateral demand to respect the physical limits of tire adhesion.
* **Safety States**: The controller switches dynamically between **Following Path**, **Braking**, and **Full Stop** based on obstacle proximity and path feasibility.

### 4. Lateral Control
Vehicle steering is managed via a **Lookahead Lateral Controller**. It calculates the steering angle by minimizing the cross-track error at a preview distance proportional to the current velocity, ensuring stable path tracking even during avoidance maneuvers.

---

## Scenarios and Results
The system was tested across multiple complex scenarios generated within the Automated Driving Toolbox:
* **Lateral Intersections**: Managing right-of-way and yielding to crossing traffic.
* **Dynamic Obstacles and Pedestrians**: Real-time avoidance of moving actors and emergency braking for pedestrians crossing the vehicle's path.

## Limitations and Future Developments
Current criticalities identified include:
* **Computational Complexity**: The high cost of calculating collision masks for all candidate paths.
* **Aggressive Dynamics**: The speed profile lacks strict constraints on Jerk, which can lead to uncomfortable transitions.
* **Sub-optimal Trajectories**: Curvature constraints are simplified during the initial graph search.

---

## Project Structure
* `main.m`: Principal simulation script containing parameters and the main loop.
* `calculateOptimalPath.m`: Graph search algorithm for trajectory selection.
* `generateSpeedProfile.m`: Forward-backward pass for velocity optimization.
* `checkFeasibility.m`: Collision detection and masking logic.
* `lateralControllerLookahead.m`: Steering control implementation.
* `updateKinematics.m`: Vehicle model integration.

## Authors
* **David Cazzaniga** – Politecnico di Milano

## Requirements
* MATLAB (R2024b recommended)
* Automated Driving Toolbox
