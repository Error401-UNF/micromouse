# Micromouse Maze Solving with A\*

**ECSE 373 Final Project**  
**Authors:** Sanika Chaturvedi, Aaron Brey, Anna Linteris  
**Date:** December 3, 2026

-----

## Overview

This project implements an autonomous simulated Micromouse in **CoppeliaSim** designed to explore, map, and solve an unknown maze using distance sensors, odometry estimates, and the **A* search algorithm*\*. Starting with zero prior knowledge of the maze layout, the robot maps out walls, calculates optimal trajectories, and navigates from the starting cell to the target goal efficiently.

-----

## Technical Specifications & Robot Hardware

  - **Simulation Environment:** CoppeliaSim controlled via Python using the ZMQ Remote API in stepped simulation mode to ensure physical synchronization.
  - **Drive System:** Differential drive setup featuring two powered drive wheels and a rear balancing caster.
      - **Wheel Radius ($R$):** 0.030 m (3 cm)
      - **Wheel Track / Spacing ($2b$):** 0.112 m (11.2 cm)
  - **Sensing:** 3 ray-type proximity sensors (pointing Front, Left, and Right).
  - **Environment Geometry:**
      - **Maze Size:** $8 \\times 8$ grid composed of $0.5\\text{ m} \\times 0.5\\text{ m}$ cells.
      - **Start Position:** Bottom-left cell `(0, 0)`.
      - **Goal Position:** Top-left cell `(0, 7)`.

-----

## Kinematics & Position Tracking

  - **Reference Frame:** A local maze coordinate frame with the origin `(0,0)` located at the starting position and $+Y$ pointing directly forward.
  - **Odometry & Control:**
      - Forward linear velocity ($v$) and angular turning rate ($\\omega$) commands are converted via inverse kinematics into left and right wheel angular speeds.
      - Simulator readings and wheel speed integration track real-time position $(x, y)$ and heading ($\\theta$) to map the robot to discrete grid cell coordinates.

-----

## Mapping & Data Representation

  - **Cell Representation:** Each grid cell utilizes a 4-bit wall representation (`North = 1`, `East = 2`, `South = 4`, `West = 8`). Neighboring cells update shared boundary walls simultaneously.
  - **Voting System for Wall Detection:**
      - **Free Vote:** Recorded when a sensor ray passes unobstructed through a cell edge.
      - **Wall Vote:** Recorded when a sensor ray hits an obstacle within 0.35 m.
      - **Wall Threshold:** An edge is classified as a wall once it accumulates at least 10 wall votes **and** has more than twice as many wall votes as free votes.
  - **Confirmed Walls:** Walls encountered directly in front of the robot during planned stops are marked as confirmed walls to prevent voting threshold overrides during re-planning.

-----

## A\* Path Planning Algorithm

  - **Evaluation Function:** $f(n) = g(n) + h(n)$
      - **$g(n)$:** Exact movement cost from start cell to node $n$ (1 unit per cell move).
      - **$h(n)$:** Manhattan distance heuristic $|x\_{\\text{goal}} - x\_n| + |y\_{\\text{goal}} - y\_n|$. Admissible heuristic ensuring shortest-path guarantees.
  - **Optimistic Exploration Policy:** Edges not yet observed by the robot are treated as open. A\* actively explores the most promising path first; if an entire route is traversed without discovering new blocking walls, the path is mathematically guaranteed to be the shortest path.

-----

## Maze Solving Methods

### Method 1: Hybrid Wall-Following & Iterative A\* Learning

1.  **Run 1 (Initial Wall-Following Exploration):**
      - Follows right-hand wall rule to reach the goal cell:
          - Front wall $\\le 0.12\\text{ m}$: Turn 90° left.
          - Right wall missing $\> 0.20\\text{ m}$: Move 4.5 cm forward, turn 90° right, resume wall tracking.
          - Straight navigation: PD controller maintains 0.10 m offset from right wall at 0.08 m/s ($\\omega = 1.2(0.10 - d\_R) - 1.8\\Delta\\theta$).
      - Upon reaching the goal cell, Run 1 uses A\* to return to the starting cell.
2.  **Runs 2 & 3 (A* Learning & Re-planning):*\*
      - Plans shortest path from current position to goal.
      - Turns toward next cell and inspects front sensor ($\\le 0.30\\text{ m}$ detects unexpected wall).
      - If blocked: registers confirmed wall and re-plans instantly.
      - If clear: drives to cell center (includes lateral drift correction and 0.12 m emergency stop), marking edge as driven.
      - **Auto-Stop Feature:** Skips remaining exploration runs once every edge along the optimal route has been physically traversed.
3.  **Timed Final Run:**
      - Fast, continuous execution of the fully confirmed A\* route to the goal.

### Method 2: Complete Wall-Following Exploration & A\* Navigation

1.  Executes right wall-following until returning to the starting cell to map out the entire maze perimeter.
2.  Converts global sensor and odometry data into a structural grid map.
3.  Solves the maze using A\* from `(0,0)` to goal, updating the map dynamically if unknown obstacles are detected.

-----

## Key Challenges & Solutions

1.  **Voting Erasure During Re-planning:**
      - *Issue:* Newly detected walls during A\* runs only had \~3 votes, falling below the 10-vote threshold and getting wiped on re-plan.
      - *Solution:* Implemented confirmed wall flags for physical obstacle stops that bypass voting thresholds.
2.  **Route Plotting Misalignment:**
      - *Issue:* Visualization plots rendered pre-run paths cutting through newly discovered walls.
      - *Solution:* Forced path re-planning on the updated final map prior to generating final plots.
3.  **Infinite Spin on 180° U-Turns:**
      - *Issue:* Turning check relied on wrapped angles ($+180^\\circ \\to -180^\\circ$), preventing exact target angle registration.
      - *Solution:* Changed heading calculation to track cumulative angular displacement across steps.

-----

## Performance Results & Comparison

| Metric / Phase                 | Method 1                                   | Method 2                                             |
| :----------------------------- | :----------------------------------------- | :--------------------------------------------------- |
| **Run 1 Exploration Time**     | 894.9 s (reaches goal at 739.4 s)          | Higher total mapping time                            |
| **Learning Runs (Runs 2 & 3)** | 314.7 s per run (0 re-plans required)      | Variable; struggles with disconnected interior walls |
| **Total Exploration Time**     | 1524.3 s (1209.6 s with Auto-Stop)         | Slower overall completion                            |
| **Final Timed A* Run*\*        | **155.75 s** (15 moves planned, 15 driven) | Less optimal pathing if interior walls missed        |
| **Speedup vs Wall Following**  | **\~4.7× faster** (155.75 s vs 739.4 s)    | Baseline wall-following speeds                       |

  - **Repeatability:** Testing verified exact execution times and paths across multiple program runs due to the deterministic nature of the stepped simulation.
  - **Auto-Stop Efficiency:** Saved 21% of total exploration time by eliminating redundant learning runs.

-----

## Limitations

  - **Interior Walls:** Standard right wall-following cannot detect standalone interior walls disconnected from the outer perimeter.
  - **Sensor Noise:** Stray proximity readings near outer corners produce minor vote artifacts (dashed wall estimates).
  - **Physical Realism:** Position calculations rely directly on simulator state; real-world wheel slip would induce drift.
  - **Discrete Motion:** Stop-and-turn behavior at cell boundaries increases total run times.

-----

## Future Work

  - **Continuous Motion Control:** Implement smooth, non-stop velocity profiling and turning curves.
  - **Pure Encoder Odometry:** Estimate pose strictly using wheel encoders without simulator ground-truth assistance.
  - **Noise Suppression:** Refine voting algorithms to eliminate corner vote artifacts.
  - **Generalization:** Test navigation performance across randomly generated maze layouts.
