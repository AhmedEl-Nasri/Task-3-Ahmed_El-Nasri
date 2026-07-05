# Project 3: Autonomous Mobile Robot (AMR) Navigation System
**DecodeLabs Industrial Training Kit | Batch 2026**

## Project Overview
This repository contains a full architectural pipeline designed for simulating an Autonomous Mobile Robot (AMR) navigating inside highly constrained, dynamic environments. The code handles real-time environment grid building, optimal global tracking path calculations, and sudden runtime safety modifications to prevent collisions.

## Key Sub-System Modules
1. **LiDAR Distance Matrix Processing:** Converts high-frequency polar range vectors into local 2D Cartesian spatial indices to consistently map real-time structural boundaries.
2. **2D Occupancy Grid Mapping:** Houses a unified matrix tracking map representing environmental states classified split between free traversal zones and rigid wall nodes.
3. **A-Star ($A^*$) Shortest Pathfinding:** Implements an optimized heuristics search sequence algorithm across the spatial matrix network to instantly generate the lowest-cost paths from origins to destination points.
4. **Dynamic Collision Avoidance Guard:** Monitors consecutive step vectors ahead of the active chassis frame. Instantly flags emergency stop signals and commands path re-routing if dynamic obstructions compromise the planned route.

## Execution Requirements
- Python 3.x
- Dependencies: `numpy`