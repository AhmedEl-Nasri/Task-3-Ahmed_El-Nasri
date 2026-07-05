# Autonomous Mobile Robot (AMR) Navigation System 🤖

## 🌟 Overview
This project is an autonomous spatial navigation and route-planning control platform designed for wheeled mobile robotic systems. The system bridges the gap between raw environment sensor inputs and intelligent physical movement. By implementing localized distance processing arrays alongside deterministic search routines, the architecture allows mobile platforms to map dynamic layouts, plan the absolute shortest obstacle-free path, and instantly adjust velocity matrices to handle sudden environmental updates safely.

## 🤖 Components

### 1. 2D Distance Sensing Array (LiDAR)
The primary spatial awareness sensor setup. It continuously projects range vectors across the workspace to capture distance markers from surrounding structures, boundaries, and dynamic hazards.

### 2. Occupancy Grid Costmap Engine
The environmental mapping framework. It processes raw spatial range signals into a discrete matrix map, dynamically categorizing physical coordinates into traversable free space or impassable walls.

### 3. A-Star ($A^*$) Pathfinding Logic
The core navigational brain. It runs optimized heuristic graph search equations ($f(n) = g(n) + h(n)$) to instantly compute the lowest-cost path from a starting position to a target destination link.

### 4. Look-Ahead Collision Avoidance Guard
The real-time safety monitor. It scans the upcoming coordinate vectors in the active travel queue, immediately triggering emergency halt signals or re-routing parameters if a new obstacle enters the path.

## ⚙️ Features
* **Dynamic Costmap Generation:** Transforms raw polar coordinates into Cartesian array coordinates to build real-time spatial grids.
* **Heuristic Trajectory Optimization:** Uses Manhattan distance logic to guarantee the absolute shortest route selection across coordinate grids.
* **Reactive Velocity Interception:** Features an immediate safety evaluation loop to halt the robot chassis ahead of unexpected obstacle contact.

## 🖥️ System Requirements

### Hardware / Environment Constraints
* **Mobile Robotic Platform:** Differential or holonomic drive chassis constraints operating within a grid environment.
* **Dynamic Workspace Grid:** Variable layout containing static wall perimeters and unpredictable structural blockages.

### Software
* **Python 3.9 or higher:** Core language environment for the pathfinding and costmap logic.
* **NumPy:** For high-performance matrix manipulation and spatial array logic.

## 📹 Deployment Output
Watch the autonomous grid mapping and route planning simulation execution log:

`Initializing Autonomous Mobile Robot (AMR) Navigation Controller...`  
`Global path calculation complete. Real-Time Navigation State: [ PROCEED_SAFELY ]`
