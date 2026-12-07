# Micromouse Maze Solving with A\*

**ECSE 373 Final Project**  
**Authors:** Sanika Chaturvedi, Aaron Brey, Anna Linteris  
**Date:** December 6, 2026

-----
## Team Members and Roles
Sanika: 
- Responsible for A* maze solving algorithm, which was implemented in both method one and two.
- Responsible for method one implementation and use.

Aaron:
- Fully implemented the right wall following algorithm that is used within both methods.
- Fully responsible for sensor data collection. And drift correcion algorithem.
- Responsible for working with Anna's original odometry code and updating it to run smoother within the project guidelines.
- Responsible for the robot hardware and and design.
- Helped gather data and write up github page for entire project.

Anna:
- Responsible for the baseline odometry code that estimates robots position within the maze.
- Implemented code that takes data collected from right wall following algorithm and transforms it into workable data represented by a grid-like matrix.
- Fully designed and implemented maze for multiple stages of testing, allowing for movement of walls and easy changes when necessary.  
- Helped gather data and write up github page for project.


## Overview

This project implements an autonomous simulated Micromouse in **CoppeliaSim** designed to explore, map, and solve an unknown maze using proximity sensors, kinematic/simulator pose tracking, and the **A\* search algorithm**. Starting with zero prior knowledge of the maze layout, the robot maps out walls, calculates shortest paths, and navigates from the starting cell to the target goal across two distinct implementation architectures:

* **Method 1 ([`Micromouse_Astar_Integrated.py`](./Micromouse_Astar_Integrated.py)):** Multi-run hybrid wall-following and iterative A\* learning with simulator-anchored pose alignment, automated simulation resets, and a high-speed final run.
* **Method 2 ([`project_testing.py`](./project_testing.py)):** Single-session complete perimeter wall-following followed by continuous straight-segment A\* navigation using pure wheel-encoder odometry.

Note: These two methods are what will be incorporated within the demo for this project. Both methods will run through the maze (using their own algorithm) and eventually solve the maze to the best of their abilities. The final deliverable is an example of a possible 8x8 celled maze, and the results returned from each method following their implementation. 

### Motivation:
The project idea came from well known micromouse competitions, as we all had heard of them before but hadn't known the complex systems behind the robots racing. We decided that the challenge would allow us to expand on a lot of the previous knowledge we had learned through class, and apply it to a well known problem.

### ECSE373 Concepts:

- Robot Odometry
  - Tracking the robot's position and orientation as it navigated through the maze
  - Stored data within internal map
- Path Planning Algorithm
  - Developed A* algorithm to use internal map and solve maze
  - Chose Manhattan distance to calculate shortest path to and from goal
- Inverse Kinematics
  - Repeated use to determine differential drive inputs that would direct the robot to designated position. 

-----

## Approach

### Technical Specifications & Robot Hardware
* **Simulation Environment:** CoppeliaSim controlled via Python using the ZMQ Remote API (`coppeliasim_zmqremoteapi_client`) in stepped simulation mode (`sim.setStepping(True)`) to ensure deterministic physical synchronization.
* **Scene Objects:** `/Pure_Robot/Dummy` (chassis reference), `/Pure_Robot/Left_wheel`, `/Pure_Robot/Right_wheel`, and three ray-type proximity sensors (`/Pure_Robot/Front_Sensor`, `/Pure_Robot/Left_Sensor`, `/Pure_Robot/Right_Sensor`).
* **Drive System:** Differential drive setup featuring two powered drive wheels and a rear balancing caster.
  * **Wheel Radius ($R$):** $0.030\text{ m}$ ($3.0\text{ cm}$)
  * **Half-Track ($b$):** $0.056\text{ m}$ (Full wheel spacing $2b = 0.112\text{ m}$)
* **Environment Geometry:**
  * **Maze Size:** $8 \times 8$ grid composed of $0.5\text{ m} \times 0.5\text{ m}$ cells ($0.05\text{ m}$ wall thickness).
  * **Start Position:** Bottom-left cell `(0, 0)`.
  * **Goal Positions:**
    * **Method 1:** Top-left cell `(0, 7)`.
    * **Method 2:** Interior cell `(3, 4)`.

-----

## Kinematics & Coordinate Frames

* **Differential Drive Control:**
  * Left and right linear wheel velocities ($v_L, v_R$) are converted into joint angular velocity commands via $\omega_{\text{wheel}} = v / R$.
  * During point turns (`rotate_by`), rotation is tracked by accumulating wrapped step-by-step angular deltas (`wrap_angle(heading - last_heading)`) rather than comparing wrapped start/end angles, preventing infinite spin on $180^\circ$ U-turns.
* **Method 1 Frame & Pose ([`Micromouse_Astar_Integrated.py`](./Micromouse_Astar_Integrated.py)):**
  * Anchors the 2D maze frame to the robot's initial simulator pose (`sim.getObjectPosition` and front sensor quaternion orientation), with $+X$ pointing right and $+Y$ pointing forward toward the top of the maze.
  * Updates $(x, y, \theta)$ directly from simulator world coordinates transformed into the start-aligned frame, while integrating wheel joint velocities to measure cumulative distance traveled (`dist_traveled`).
* **Method 2 Frame & Pose ([`project_testing.py`](./project_testing.py)):**
  * Uses a dead-reckoning odometry frame where $+X$ is the robot's initial forward direction and $+Y$ is to its left.
  * Estimates $(x, y, \theta)$ purely via midpoint numerical integration of wheel joint velocities ($\omega = \frac{R(\omega_R - \omega_L)}{2b}$, $v = \frac{R(\omega_L + \omega_R)}{2}$) and transforms sensor hits using static CAD mount offsets (`sensor_mounts`) relative to `/Pure_Robot/Dummy`.

-----

## Mapping & Data Representation

* **Canonical Cell & Edge Representation:**
  * Each grid cell uses a 4-bit wall bitmask (`North = 1`, `East = 2`, `South = 4`, `West = 8`).
  * Physical cell boundaries are stored canonically as the `North` or `East` edge of a single cell (`canonical_edge`), combining sensor evidence from both sides and updating adjacent cells simultaneously (`set_wall`).
* **Ray-Casting Voting System (`mark_ray`):**
  * Axis-aligned sensor rays (within $\pm 10^\circ$ of cardinal directions, up to `max_map_dist = 0.35 m`, or `0.20 m` during turns) are stepped in $0.05\text{ m}$ increments.
  * **Free Vote:** Recorded for every cell edge crossed by an unobstructed ray segment.
  * **Wall Vote:** Recorded on the edge immediately preceding a valid proximity hit.
  * **Acceptance Threshold:** An edge is classified as a wall when it accumulates `min_wall_votes >= 10` **and** `wall_votes > 2.0 * free_votes`.
* **Confirmed Walls:** Walls detected directly ahead during A\* pre-checks or emergency stops are stored in `confirmed_walls`, bypassing vote thresholds so they cannot be erased when `build_grid()` reconstructs the map during re-planning.

-----

## A\* Path Planning Algorithm

* **Evaluation Function:** $f(n) = g(n) + h(n)$
  * **$g(n)$:** Exact movement cost from the current cell to node $n$ ($1$ per cell transition).
  * **$h(n)$:** Manhattan distance heuristic $|x_{\text{goal}} - x_n| + |y_{\text{goal}} - y_n|$.
* **Optimistic Exploration Policy:** Unobserved edges default to open (`0`), directing A\* along the shortest plausible route. Whenever a new wall blocks the planned path, the edge is added to `confirmed_walls` and A\* immediately re-plans from the robot's current cell (up to `max_replans = 40`).

-----

## Maze Solving Methods

### Method 1: Hybrid Wall-Following & Iterative A\* Learning ([`Micromouse_Astar_Integrated.py`](./Micromouse_Astar_Integrated.py))

Executes up to 3 exploration runs followed by a timed final speed run, automatically resetting CoppeliaSim (`restart_simulation`) between runs while preserving learned votes, confirmed walls, and driven edges:

1. **Exploration Run 1 (Right-Wall Following + A\* Return):**
   * Follows the right-hand wall at `0.15 m/s` (`target_dist = 0.10 m`, `front_thresh = 0.12 m`, `right_open_thresh = 0.20 m`) using a PD lateral/heading controller ($\omega = 1.2(d_{\text{target}} - d_R) - 1.8\Delta\theta$) with passive straightaway heading drift resets.
   * Stops immediately upon entering `GOAL_CELL = (0, 7)` (`EXPLORE_STOP_AT_GOAL = True`) and uses A\* (`0.15 m/s`) to navigate back to `(0, 0)` (`RUN1_RETURN_TO_START = True`).
2. **Exploration Runs 2–3 (Iterative A\* Learning & Auto-Stop):**
   * Drives `start -> goal -> start` at `0.15 m/s`, checking `PRECHECK_DIST = 0.30 m` before each step and `STOP_DIST = 0.12 m` while driving, with lateral centering corrections (`3.0 * lateral`).
   * **Auto-Stop Convergence (`STOP_WHEN_CONVERGED`):** After at least `MIN_EXPLORATION_RUNS = 2` runs, if every edge along the shortest A\* path has been physically traversed (`driven_edges`), remaining exploration runs are skipped.
3. **Final Timed Speed Run:**
   * Resets to `(0, 0)` and executes the verified shortest A\* path at `SPEED_RUN_SPEED = 0.50 m/s`, logging metrics to `micromouse_output/performance_log.csv` and saving diagnostic PNGs.

### Method 2: Single-Session Loop Exploration & Merged-Segment A\* ([`project_testing.py`](./project_testing.py))

1. **Phase 1 (Complete Perimeter Loop Exploration):**
   * Runs right-hand wall-following at `0.18 m/s` (`target_dist = 0.10 m`, `front_thresh = 0.12 m`, `right_open_thresh = 0.20 m`) until the robot travels more than `2.0 m` and returns to `(0, 0)` within `35°` of its initial heading.
   * Saves the pre-A\* grid map to `maze_grid_explored.png`.
2. **Phase 2 (Straight-Run A\* Navigation):**
   * Plans an A\* path from `(0, 0)` to `GOAL_CELL = (3, 4)` and drives it at `0.20 m/s` without resetting the simulation.
   * **Collinear Segment Merging:** Groups consecutive moves in the same cardinal direction into a single continuous straight run (`run_length`), braking only at the end of the straightaway rather than stopping at every cell center.
   * Adjusts emergency stopping distance dynamically for speed (`STOP_DIST + 0.2 * base_speed`) and outputs `maze_grid.png` and `maze_map.png`.

-----

## Key Challenges & Solutions

1. **Voting Erasure During Re-planning:**
   * *Issue:* Newly discovered walls encountered during A\* runs accumulated too few sensor hits to clear the 10-vote threshold and disappeared when `build_grid()` ran.
   * *Solution:* Added `confirmed_walls` for physical front-sensor stops so newly discovered walls persist unconditionally across re-plans.
2. **Infinite Spin on $180^\circ$ U-Turns:**
   * *Issue:* Comparing wrapped angles directly (`heading - start_heading`) prevented $180^\circ$ turns from registering completion due to $\pm\pi$ wrap-around.
   * *Solution:* Accumulated incremental wrapped angle deltas (`turned += wrap_angle(heading - last_heading)`) inside `rotate_by`.
3. **Route Plotting Misalignment:**
   * *Issue:* Final plots initially displayed the pre-run route cutting through walls discovered mid-run.
   * *Solution:* Re-ran `plan_astar()` on the updated grid prior to rendering final figures and plotted `executed_route` separately when re-planning occurred.

-----

## Summary Flow chart

![image](summary_flow_chart.png)

-----

## Results

### Method 1 (`micromouse_output/performance_log.csv` & Plots)

Below is an example of method 1 working through a maze. Later, you will see method 2 working through the same maze example.  

![image](assets/newss5.png)

Screenshot of the maze used for this test. (Same as seen in method 2)


![image](assets/m1r1.png)

First run done by robot

![image](assets/m1r2.png)

Second run done by robot, collecting more data and finalizing path 

![image](assets/m1rf.png)

The final run done by the robot


### Data Collected:

Below are the results from multiple tests.

| Session Timestamp | Run 1 Time (Goal Seen) | Run 2 / Run 3 | Final A* Run | Notes |
| :--- | :--- | :--- | :--- | :--- |
| `20261203_113910` | `533.6 s` (`370.9 s`) | Run 2: `280.6 s` (1 replan); Run 3 skipped (`2` runs) | **`95.7 s`** (`23` moves, `0` replans) | `814.2 s` total explore; 19 moves planned after Run 1, 23 moves in Run 2 & final A* |
| `20261203_124400` | `894.9 s` (`739.4 s`) | Run 2: `314.7 s` (0 replans); Run 3: `314.7 s` (0 replans) | **`155.75 s`** (`15` moves, `0` replans) | `1524.3 s` total explore (`3` runs) |
| `20261203_124758` | `894.9 s` (`739.4 s`) | Run 2: `314.7 s` (0 replans); stopped at `2` runs | `155.75 s` (`15` moves, `0` replans) | `1209.6 s` total explore with convergence stop |
| `20261203_133731` | `590.2 s` (`374.0 s`) | None (`1` run) | Not completed (`False`) | Run 1 mapped 15-move A* route before stopping near `(0, 0)` |
|`20261206_232947` | `904.15 s` (`719.35 s`) | Run 2: `302.9 s` (1 replan); Run 3 skipped (2 runs) | `99.0 s` (`15` moves, `0` replans) |	`1207.05 s` total explore; A* successfully planned and drove all 15 moves; 1087.0 s wall-clock total |

### Method 2:

Now, method 2 solving the same maze as seen below. 

![image](assets/newss5.png)

Screenshot of the maze used for this test. (Same as seen from method 1.

![image](assets/new5Figure1.png)

Display of an example run after right wall following. This shows the pure data collected from the three sensors and estimated odometry.


![image](assets/new5Figure2.png)

Internal maze after processing the data, with the final path the robot took to solve the maze


Please note: there are many examples of both methods running through different styles of mazes, as well as an mp4 video for each method in the folders above. 

### Method 1 vs. Method 2 Overview

| Metric / Feature               | Method 1 ([`Micromouse_Astar_Integrated.py`](./Micromouse_Astar_Integrated.py)) | Method 2 ([`project_testing.py`](./project_testing.py))                        |
| :----------------------------- | :---------------------------------------------------------------------------- | :----------------------------------------------------- |
| **Pose Estimation**            | Simulator world pose + wheel distance                                         | Pure wheel-velocity midpoint odometry                  |
| **Goal Cell**                  | `(0, 7)`                                                                      | `(0, 7)`                                               |
| **Run 1 Exploration Time**     | `533.6 s`–`894.9 s` (goal first seen at `370.9 s`–`739.4 s`)                  | Full perimeter loop back to `(0, 0)`                   |
| **Learning Runs (Runs 2 & 3)** | `280.6 s`–`314.7 s` per run (`0`–`1` replans)                                 | None (single-pass A\* after wall-following)            |
| **Total Exploration Time**     | `814.2 s` (`2` runs), `1209.6 s` (`2` runs), `1524.3 s` (`3` runs)            | Single continuous session                              |
| **Final Timed A\* Run**        | **`95.7 s`** (`23` moves) / **`155.75 s`** (`15` moves), `0` replans        | `0.20 m/s` with merged straight segments               |
| **Speedup vs Wall Following**  | **~3.9×–5.6×** faster than Run 1 times                                        | Faster straightaways via multi-cell segment merging    |

* **Repeatability:** Stepped simulation mode (`sim.setStepping(True)`) produces deterministic execution times and trajectories across repeated runs.
* **Auto-Stop Efficiency:** Skipping Run 3 once all shortest-path edges were verified in `driven_edges` reduced total exploration time in the `124758` run by **20.6%** (`1524.3 s` to `1209.6 s`).


-----

Although both methods worked, there are many areas for improvement within the design. We also wish that more qualitative methods to compare the two working methods were available, but some communication restrictions, time availability, and overall coding limitations made it difficult to do so. That being said, we do think that the basic line of success that we had originally set for ourselves was passed. The robot does successfully solve basic mazes, while implementing elements that we learned in ECSE 373. 

#### Limitations

* **Disconnected Interior Walls:** Right-hand wall-following cannot observe standalone interior wall islands not connected to the outer boundary during Phase 1/Run 1, requiring A\* re-planning if encountered later.
* **Stray Corner Vote Artifacts:** Proximity rays grazing wall edges at oblique angles near cell corners can generate minor sub-threshold wall votes (rendered as orange dashed lines).
* **Discrete Cell-by-Cell Braking (Method 1):** Method 1 decelerates at every cell boundary (`remaining <= 0.018 m`), whereas Method 2 merges straight segments into continuous runs.
* **Odometry Drift vs. Simulator Ground Truth:** Method 1 relies on simulator ground-truth coordinates for localization, while Method 2's pure encoder odometry is susceptible to cumulative drift over long runs without wall-distance re-anchoring during A\* segments.

-----

## Conclusion

In the end we did successfully implement two methods two solve a maze using a differential drive robot. The robot was able to complete the maze in most of its runs, and overall worked as intended. Still, to make the robot run more consistently and with less error, there are opportunities for future improvements. 

### Future Work:

* **Combine Straight-Segment Merging with Iterative Learning:** Port Method 2's collinear segment merging into Method 1's `0.50 m/s` speed run to eliminate per-cell braking overhead.
* **Pure Odometry with Wall-Based Localization:** Replace Method 1's simulator ground-truth pose calls with Method 2's wheel-encoder odometry augmented by lateral wall-distance corrections during A\* runs.
* **Corner Noise Filtering:** Tighten angular alignment thresholds or ignore rays near cell-corner intersections to eliminate dashed orange vote artifacts.
