import math
import os
import csv
import time
import signal
import heapq
from datetime import datetime

import matplotlib
import matplotlib.pyplot as plt
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

# 8x8 cells
# walls: .05m width, .5m length
# cells: .5x.5

cell_size = 0.5
num_cells = 8
start_cell = (0, 0)
# The robot starts in the lower-left cell. The map frame is anchored to the
# simulator's actual initial pose: +X is the robot's initial right, +Y is its
# initial forward direction (toward the top of the maze in the supplied view).
# Therefore the top-left goal is cell (0, 7).
GOAL_CELL = (0, 7)

# ---------------------------------------------------------------------------
# Run configuration
# ---------------------------------------------------------------------------
NUM_EXPLORATION_RUNS = 3      # MAXIMUM runs: run 1 = right-wall follow, runs 2..N = A* learning runs
STOP_WHEN_CONVERGED = True    # skip remaining runs once the shortest route is fully verified
MIN_EXPLORATION_RUNS = 2      # always do at least this many exploration runs
EXPLORE_STOP_AT_GOAL = True   # run 1: stop wall-following when the goal cell is reached
RUN1_RETURN_TO_START = True   # run 1: then drive back to the start cell with A*
RETURN_TO_START = True        # learning runs drive start -> goal -> start (sees more walls)
LEARNING_SPEED = 0.15         # m/s during learning runs
SPEED_RUN_SPEED = 0.5        # m/s during the final timed A* run
PRECHECK_DIST = 0.30          # front reading (m) at a cell center that means "wall on the next edge"
STOP_DIST = 0.12              # emergency front stop while driving (m)
SHOW_PLOTS_AT_END = True      # all figures are saved as PNGs either way

# Wall bitmask: one bit per side of a cell
N, E, S, W = 1, 2, 4, 8
opp = {N: S, E: W, S: N, W: E}
# Map-frame ray directions: +X right, +Y toward the top of the maze.
dirs = [(E, 1, 0), (N, 0, 1), (W, -1, 0), (S, 0, -1)]

wall, free = 0, 1

OUTPUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "micromouse_output")


def cell_center(cell):
    """Return the center of a cell in the start-aligned maze frame."""
    cx, cy = cell
    return (
        (cx - start_cell[0]) * cell_size,
        (cy - start_cell[1]) * cell_size
    )


def canonical_edge(cell, bit):
    """Every physical edge is stored once, as the N or E edge of one cell."""
    cx, cy = cell
    if bit in (W, S):
        _, dx, dy = next(d for d in dirs if d[0] == bit)
        return cx + dx, cy + dy, opp[bit]
    return cx, cy, bit


class MicromouseController:
    def __init__(self):
        self.client = RemoteAPIClient()
        self.sim = self.client.require('sim')

        # Handles
        self.robot_position = self.sim.getObject('/Pure_Robot/Dummy')
        self.left_sensor = self.sim.getObject('/Pure_Robot/Left_Sensor')
        self.right_sensor = self.sim.getObject('/Pure_Robot/Right_Sensor')
        self.front_sensor = self.sim.getObject('/Pure_Robot/Front_Sensor')
        self.left_wheel = self.sim.getObject('/Pure_Robot/Left_wheel')
        self.right_wheel = self.sim.getObject('/Pure_Robot/Right_wheel')

        # Robot geometry
        self.b = (0.112 / 2.0)
        self.R = 0.030
        self.e = 0.01

        # Anchor the map to the robot's REAL simulator pose at the start.
        self.world_origin = self.sim.getObjectPosition(self.robot_position, -1)[:2]
        self.start_heading_world = self.sensor_world_angle(self.front_sensor)
        self.map_right = (math.sin(self.start_heading_world),
                          -math.cos(self.start_heading_world))
        self.map_forward = (math.cos(self.start_heading_world),
                            math.sin(self.start_heading_world))

        # Internal state is measured in the aligned map frame.
        self.x = 0.0
        self.y = 0.0
        self.heading = 0.0
        self.dist_traveled = 0.0
        self.running = True
        self.abort = False            # set by Ctrl+C; survives simulator resets
        self.is_turning = False
        self.run_start_time = 0.0
        self.goal_time = None

        # Mapping & trace storage (kept for the whole program, across resets)
        self.path_history = [(0.0, 0.0)]
        self.wall_points = {'front': [], 'left': [], 'right': []}
        self.grid = [[0 for _ in range(num_cells)] for _ in range(num_cells)]
        self.votes = {}
        self.confirmed_walls = set()  # edges the robot physically stopped at
        self.driven_edges = set()     # edges the robot has physically driven through (known open)
        self.visited = set()
        self.executed_route = []
        self.replan_count = 0

    # ------------------------------------------------------------------ basics
    def wrap_angle(self, angle):
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    def set_wheel_velocities(self, v_left, v_right):
        self.sim.setJointTargetVelocity(self.left_wheel, v_left / self.R)
        self.sim.setJointTargetVelocity(self.right_wheel, v_right / self.R)

    def read_sensor(self, handle):
        res, dist, _, _, _ = self.sim.readProximitySensor(handle)
        return (res > 0), (dist if res > 0 else 999.0)

    def world_to_map(self, world_x, world_y):
        """Transform a simulator XY position into the start-aligned maze frame."""
        dx = world_x - self.world_origin[0]
        dy = world_y - self.world_origin[1]
        map_x = dx * self.map_right[0] + dy * self.map_right[1]
        map_y = dx * self.map_forward[0] + dy * self.map_forward[1]
        return map_x, map_y

    def sensor_world_angle(self, handle):
        """Return the world XY angle of a proximity sensor's local +Z sensing axis."""
        qx, qy, qz, qw = self.sim.getObjectQuaternion(handle, -1)
        dx = 2.0 * (qx * qz + qw * qy)
        dy = 2.0 * (qy * qz - qw * qx)
        if abs(dx) + abs(dy) < 1e-9:
            return self.sim.getObjectOrientation(handle, -1)[2]
        return math.atan2(dy, dx)

    def update_odometry(self, dt):
        """Use simulator pose for map alignment; wheel speeds still measure distance."""
        w_l = self.sim.getJointVelocity(self.left_wheel)
        w_r = self.sim.getJointVelocity(self.right_wheel)
        v_linear = 0.5 * self.R * (w_l + w_r)
        self.dist_traveled += abs(v_linear) * dt

        world_pos = self.sim.getObjectPosition(self.robot_position, -1)
        self.x, self.y = self.world_to_map(world_pos[0], world_pos[1])
        front_world_angle = self.sensor_world_angle(self.front_sensor)
        self.heading = self.wrap_angle(front_world_angle - self.start_heading_world)
        self.path_history.append((self.x, self.y))
        return w_l, w_r

    def sim_elapsed(self):
        """Simulated seconds since the current run started."""
        return self.sim.getSimulationTime() - self.run_start_time

    def restart_simulation(self):
        """Stop and restart CoppeliaSim so the robot is back at the start pose.
        The learned map (votes, confirmed walls, visited cells) is kept."""
        self.set_wheel_velocities(0.0, 0.0)
        if self.sim.getSimulationState() != self.sim.simulation_stopped:
            self.sim.stopSimulation()
            while self.sim.getSimulationState() != self.sim.simulation_stopped:
                time.sleep(0.01)

        self.sim.setStepping(True)
        self.sim.startSimulation()
        self.sim.step()
        self.set_wheel_velocities(0.0, 0.0)

        self.running = not self.abort
        self.is_turning = False
        self.goal_found = False
        self.goal_time = None
        self.path_history = []
        self.update_odometry(self.sim.getSimulationTimeStep())
        self.dist_traveled = 0.0
        self.run_start_time = self.sim.getSimulationTime()

        reset_cell = self.world_to_cell(self.x, self.y)
        if reset_cell != start_cell:
            print(f"WARNING: robot reset to cell {reset_cell}, expected {start_cell}.")
            return False
        return True

    # ------------------------------------------------------------------ mapping
    def world_to_cell(self, wx, wy):
        """Convert start-aligned map coordinates to maze cell indices."""
        cx = start_cell[0] + math.floor((wx + cell_size / 2.0) / cell_size)
        cy = start_cell[1] + math.floor((wy + cell_size / 2.0) / cell_size)
        return cx, cy

    def note_goal(self, stop_at_goal):
        """Record the first time the goal cell is entered. Returns True if the
        caller should stop (only when stop_at_goal is True)."""
        if self.world_to_cell(self.x, self.y) != GOAL_CELL:
            return False
        if self.goal_time is None:
            self.goal_found = True
            self.goal_time = self.sim_elapsed()
            gx, gy = cell_center(GOAL_CELL)
            print(f"\nGOAL CELL {GOAL_CELL} first reached after {self.goal_time:.1f} s "
                  f"(center error {math.hypot(self.x - gx, self.y - gy):.3f} m).")
        if stop_at_goal:
            self.running = False
            self.set_wheel_velocities(0.0, 0.0)
            return True
        return False

    def set_wall(self, cx, cy, bit):
        """Set a wall on one side of a cell AND the matching side of its neighbor."""
        _, dx, dy = next(d for d in dirs if d[0] == bit)
        if 0 <= cx < num_cells and 0 <= cy < num_cells:
            self.grid[cx][cy] |= bit
        nx, ny = cx + dx, cy + dy
        if 0 <= nx < num_cells and 0 <= ny < num_cells:
            self.grid[nx][ny] |= opp[bit]

    def vote(self, cell, bit, kind):
        """Add evidence for/against a wall on side `bit` of `cell`."""
        cx, cy, bit = canonical_edge(cell, bit)
        if -1 <= cx <= num_cells and -1 <= cy <= num_cells:
            self.votes.setdefault((cx, cy, bit), [0, 0])[kind] += 1

    def confirm_wall(self, cell, bit):
        """A wall the robot physically stopped in front of. Unlike votes, this is
        never removed by build_grid, so replanning can't 'forget' it."""
        self.confirmed_walls.add(canonical_edge(cell, bit))

    def mark_ray(self, sx, sy, ray_world_angle, hit_dist, max_dist, step=0.05):
        """
        Record what one sensor ray tells us.
        - Every cell edge the ray passes through is evidence of NO wall (free).
        - A valid hit is evidence of a wall (wall) on the edge just before the hit.
        """
        k_float = ray_world_angle / (math.pi / 2.0)
        k = round(k_float)
        if abs(k_float - k) * 90.0 > 10.0:   # not axis-aligned (e.g. mid-turn): ignore
            return
        bit, dx, dy = dirs[k % 4]
        ux, uy = math.cos(ray_world_angle), math.sin(ray_world_angle)

        free_len = (hit_dist - 0.04) if hit_dist is not None else max_dist

        prev = self.world_to_cell(sx, sy)
        s = step
        while s <= free_len:
            cur = self.world_to_cell(sx + s * ux, sy + s * uy)
            if cur != prev:
                if (cur[0] - prev[0], cur[1] - prev[1]) == (dx, dy):
                    self.vote(prev, bit, free)
                prev = cur
            s += step

        if hit_dist is not None:
            cell = self.world_to_cell(sx + free_len * ux, sy + free_len * uy)
            self.vote(cell, bit, wall)

    def wall_accepted(self, w, f, min_wall_votes=10, ratio=2.0):
        return w >= min_wall_votes and w > ratio * f

    def build_grid(self, min_wall_votes=10, ratio=2.0):
        """Votes that pass the threshold + every confirmed wall -> wall bitmask grid."""
        self.grid = [[0 for _ in range(num_cells)] for _ in range(num_cells)]
        for (cx, cy, bit), (w, f) in self.votes.items():
            if self.wall_accepted(w, f, min_wall_votes, ratio):
                self.set_wall(cx, cy, bit)
        for (cx, cy, bit) in self.confirmed_walls:
            self.set_wall(cx, cy, bit)

    def record_walls(self, max_map_dist=0.35):
        """Project each sensor ray using its actual simulator pose and orientation."""
        self.visited.add(self.world_to_cell(self.x, self.y))

        sensor_handles = {
            'front': self.front_sensor,
            'left': self.left_sensor,
            'right': self.right_sensor,
        }

        for name, handle in sensor_handles.items():
            hit, dist = self.read_sensor(handle)
            in_range = hit and dist <= max_map_dist

            sensor_world_pos = self.sim.getObjectPosition(handle, -1)
            sx, sy = self.world_to_map(sensor_world_pos[0], sensor_world_pos[1])

            ray_world_angle = self.sensor_world_angle(handle)
            world_dx = math.cos(ray_world_angle)
            world_dy = math.sin(ray_world_angle)
            map_dx = world_dx * self.map_right[0] + world_dy * self.map_right[1]
            map_dy = world_dx * self.map_forward[0] + world_dy * self.map_forward[1]
            ray_map_angle = math.atan2(map_dy, map_dx)

            if in_range:
                wx = sx + dist * math.cos(ray_map_angle)
                wy = sy + dist * math.sin(ray_map_angle)
                self.wall_points[name].append((wx, wy))

            self.mark_ray(sx, sy, ray_map_angle,
                          dist if in_range else None, max_map_dist)

    # ------------------------------------------------------------------ plotting
    def _save_figure(self, fig, filename):
        os.makedirs(OUTPUT_DIR, exist_ok=True)
        output_path = os.path.join(OUTPUT_DIR, filename)
        fig.tight_layout()
        fig.savefig(output_path, dpi=150, bbox_inches='tight')
        print(f"Saved figure to {output_path}")
        return output_path

    def draw_edge(self, ax, cx, cy, bit, **style):
        """Draw a cell edge with positive map Y pointing toward the maze top."""
        x0 = (cx - start_cell[0] - 0.5) * cell_size
        y0 = (cy - start_cell[1] - 0.5) * cell_size
        xs, ys = {
            N: ([x0, x0 + cell_size], [y0 + cell_size] * 2),
            S: ([x0, x0 + cell_size], [y0] * 2),
            E: ([x0 + cell_size] * 2, [y0, y0 + cell_size]),
            W: ([x0] * 2, [y0, y0 + cell_size]),
        }[bit]
        ax.plot(xs, ys, **style)

    def _set_maze_axes(self, ax, title):
        left = (0 - start_cell[0] - 0.5) * cell_size
        right = (num_cells - start_cell[0] - 0.5) * cell_size
        bottom = (0 - start_cell[1] - 0.5) * cell_size
        top = (num_cells - start_cell[1] - 0.5) * cell_size
        ax.set_xlim(left - 0.1, right + 0.1)
        ax.set_ylim(bottom - 0.1, top + 0.1)
        ax.set_aspect('equal', adjustable='box')
        ax.set_title(title)
        ax.set_xlabel('Maze X (m)')
        ax.set_ylabel('Maze Y (m), top of maze upward')
        # Legend outside the maze so it never hides cells.
        ax.legend(loc='upper left', bbox_to_anchor=(1.01, 1.0), fontsize=9)

    def plot_map(self, filename, path=None, title='Sensor Hits & Robot Path'):
        """Raw sensor hits plus a robot path."""
        fig, ax = plt.subplots(figsize=(11, 9))
        colors = {'right': '#1f77b4', 'left': '#2ca02c', 'front': '#ff7f0e'}
        for name, pts in self.wall_points.items():
            if pts:
                ax.scatter([p[0] for p in pts], [p[1] for p in pts], s=6,
                           c=colors[name], alpha=0.75, label=f'{name.capitalize()} sensor walls')
        if path:
            ax.plot([p[0] for p in path], [p[1] for p in path], color='black',
                    linewidth=1.5, label='Robot path (simulator pose)')
            ax.scatter([path[0][0]], [path[0][1]], color='lime', edgecolors='black',
                       s=80, zorder=5, label='Start')
            ax.scatter([path[-1][0]], [path[-1][1]], color='red', edgecolors='black',
                       s=80, zorder=5, label='Final position')
        gx, gy = cell_center(GOAL_CELL)
        ax.scatter([gx], [gy], marker='*', color='gold', edgecolors='black', s=180,
                   zorder=6, label=f'Goal {GOAL_CELL}')
        ax.grid(True, linestyle='--', alpha=0.4)
        self._set_maze_axes(ax, title)
        return self._save_figure(fig, filename)

    def plot_grid(self, filename, title, path=None, planned_route=None,
                  executed_route=None, show_debug=True):
        """Cell map built from the CURRENT votes + confirmed walls.

        Black lines    = walls in the map used by A*
        Light blue     = cells the robot has visited (any run so far)
        Orange dashed  = edges with some wall hits that did not pass the vote threshold
        Magenta        = A* route planned on this map
        Purple dashed  = cells actually driven (only drawn if it differs from magenta)
        Red line       = the robot's real path in this run
        """
        self.build_grid()
        fig, ax = plt.subplots(figsize=(11, 9))

        for cx in range(num_cells):
            for cy in range(num_cells):
                x0 = (cx - start_cell[0] - 0.5) * cell_size
                y0 = (cy - start_cell[1] - 0.5) * cell_size
                if (cx, cy) == GOAL_CELL:
                    face, cell_edge, lw = '#fde68a', 'goldenrod', 2.0
                else:
                    face = '#dbeafe' if (cx, cy) in self.visited else 'none'
                    cell_edge, lw = 'lightgray', 0.8
                ax.add_patch(plt.Rectangle((x0, y0), cell_size, cell_size,
                                           facecolor=face, edgecolor=cell_edge,
                                           linewidth=lw, alpha=0.8))
                for bit in (N, E, S, W):
                    if self.grid[cx][cy] & bit:
                        self.draw_edge(ax, cx, cy, bit, color='black', lw=3)

        if show_debug:
            for key, (w, f) in self.votes.items():
                cx, cy, bit = key
                if w > 0 and not self.wall_accepted(w, f) and key not in self.confirmed_walls:
                    self.draw_edge(ax, cx, cy, bit, color='orange', lw=1.5, ls='--')
            for pts in self.wall_points.values():
                if pts:
                    ax.scatter([p[0] for p in pts], [p[1] for p in pts],
                               s=3, c='tab:red', alpha=0.35)

        if path:
            ax.plot([p[0] for p in path], [p[1] for p in path], color='tab:red',
                    lw=1.5, alpha=0.8, label='Robot actual path (this run)', zorder=7)

        if planned_route:
            pts = [cell_center(c) for c in planned_route]
            ax.plot([p[0] for p in pts], [p[1] for p in pts], color='magenta',
                    linewidth=3, marker='o', markersize=4, alpha=0.85,
                    label=f'A* route ({len(planned_route) - 1} moves)', zorder=8)

        if executed_route and executed_route != planned_route:
            pts = [cell_center(c) for c in executed_route]
            ax.plot([p[0] for p in pts], [p[1] for p in pts], color='tab:purple',
                    linewidth=2, ls='--', marker='s', markersize=3,
                    label=f'Cells actually driven ({len(executed_route) - 1} moves)', zorder=9)

        sx, sy = cell_center(start_cell)
        ax.scatter([sx], [sy], marker='o', color='lime', edgecolors='black',
                   s=90, zorder=10, label='Start cell')
        gx, gy = cell_center(GOAL_CELL)
        ax.scatter([gx], [gy], marker='*', color='gold', edgecolors='black',
                   s=180, zorder=10, label=f'Goal {GOAL_CELL}')

        self._set_maze_axes(ax, title)
        return self._save_figure(fig, filename)

    # ------------------------------------------------------------------ motion
    def rotate_by(self, target_delta_rad, turn_speed=0.025, max_turn_map_dist=0.20):
        """Positive = LEFT turn (vR > vL). Negative = RIGHT turn (vL > vR)."""
        self.is_turning = True
        try:
            direction = 1 if target_delta_rad > 0 else -1
            self.set_wheel_velocities(-direction * turn_speed, direction * turn_speed)

            scan_log = []
            dt = self.sim.getSimulationTimeStep()

            # Accumulate the rotation step by step. Comparing the WRAPPED angle
            # (heading - start) can never exceed 180 deg, so a U-turn never ended.
            turned = 0.0
            last_heading = self.heading
            turn_steps = 0
            while (self.running and turn_steps < 5000
                   and abs(turned) < abs(target_delta_rad)):
                turn_steps += 1
                self.sim.step()
                self.update_odometry(dt)
                turned += self.wrap_angle(self.heading - last_heading)
                last_heading = self.heading
                self.record_walls(max_map_dist=max_turn_map_dist)
                scan_log.append((
                    self.heading,
                    self.read_sensor(self.left_sensor),
                    self.read_sensor(self.right_sensor)
                ))

            self.set_wheel_velocities(0.0, 0.0)
            self.sim.step()
            self.update_odometry(dt)
            self.record_walls(max_map_dist=max_turn_map_dist)
            return scan_log
        finally:
            self.is_turning = False

    def rotate_to(self, target_angle_rad, turn_speed=0.025):
        """Rotates to an absolute wrapped target heading."""
        delta = self.wrap_angle(target_angle_rad - self.heading)
        if abs(delta) > math.radians(0.5):
            self.rotate_by(delta, turn_speed=turn_speed)

    def follow_right_wall(self, target_dist=0.06, front_thresh=0.085, right_open_thresh=0.14,
                          base_speed=0.03, stop_at_goal=False):
        dt = self.sim.getSimulationTimeStep()
        ninety_deg = math.pi / 2.0
        target_heading = round(self.heading / ninety_deg) * ninety_deg

        kp = 1.2
        k_theta = 1.8
        step_count = 0
        straight_samples = []

        while self.running:
            self.sim.step()
            w_l, w_r = self.update_odometry(dt)
            step_count += 1

            if not self.is_turning:
                self.record_walls(max_map_dist=0.35)

            if self.note_goal(stop_at_goal):
                break

            # End after a substantial traversal returns to the start cell with
            # approximately the original heading.
            if (self.dist_traveled >= 12.0
                    and self.world_to_cell(self.x, self.y) == start_cell):
                print(f"\nFULL EXPLORATION LOOP at step {step_count}; "
                      f"distance travelled: {self.dist_traveled:.2f} m")
                self.set_wheel_velocities(0.0, 0.0)
                break

            if step_count >= 30000:
                print("\nSafety stop: reached 30,000 simulation steps before closing the loop.")
                self.set_wheel_velocities(0.0, 0.0)
                break

            front_hit, front_d = self.read_sensor(self.front_sensor)
            right_hit, right_d = self.read_sensor(self.right_sensor)
            delta_theta = self.wrap_angle(self.heading - target_heading)
            true_right_d = right_d * math.cos(delta_theta) if right_hit else 999.0

            # 1. Front wall -> turn 90 degrees LEFT
            if front_hit and front_d <= front_thresh:
                print(f"[Step {step_count}] FRONT wall ({front_d:.3f}m) -> Turning 90° LEFT")
                self.set_wheel_velocities(0.0, 0.0)
                self.sim.step()
                self.update_odometry(dt)

                target_heading = self.wrap_angle(target_heading + ninety_deg)
                self.rotate_to(target_heading, turn_speed=0.025)
                straight_samples.clear()
                continue

            # 2. Right opening -> clear the corner, then turn RIGHT
            if (not right_hit) or (true_right_d > right_open_thresh):
                print(f"[Step {step_count}] RIGHT OPENING (hit={right_hit}, R_true={true_right_d:.3f}m) -> turning RIGHT")

                start_s = self.dist_traveled
                self.set_wheel_velocities(base_speed, base_speed)
                while self.running and (self.dist_traveled - start_s) < 0.045:
                    self.sim.step()
                    self.update_odometry(dt)
                    if self.note_goal(stop_at_goal):
                        break
                    f_hit, f_d = self.read_sensor(self.front_sensor)
                    if f_hit and f_d <= front_thresh:
                        break

                self.set_wheel_velocities(0.0, 0.0)
                if not self.running:
                    break
                target_heading = self.wrap_angle(target_heading - ninety_deg)
                self.rotate_to(target_heading, turn_speed=0.025)
                straight_samples.clear()

                # Drive forward until a close right wall is re-acquired
                while self.running:
                    self.sim.step()
                    self.update_odometry(dt)
                    self.record_walls(max_map_dist=0.35)
                    if self.note_goal(stop_at_goal):
                        break
                    f_hit, f_d = self.read_sensor(self.front_sensor)
                    r_hit, r_d = self.read_sensor(self.right_sensor)
                    if (r_hit and r_d < right_open_thresh) or (f_hit and f_d <= front_thresh):
                        break
                    self.set_wheel_velocities(base_speed, base_speed)
                if not self.running:
                    break
                continue

            # 3. Continuous right wall -> PD lateral + heading control
            dist_error = target_dist - true_right_d
            omega = (kp * dist_error) - (k_theta * delta_theta)

            max_diff = 0.35 * base_speed
            diff = max(-max_diff, min(max_diff, omega * self.b))

            v_left = base_speed - diff
            v_right = base_speed + diff

            if abs(v_right - v_left) < 0.002:
                straight_samples.append((self.dist_traveled, true_right_d))
                if (self.dist_traveled - straight_samples[0][0]) >= 0.08:
                    s0, d0 = straight_samples[0]
                    ds = self.dist_traveled - s0
                    dd = true_right_d - d0
                    true_delta = math.asin(max(-0.25, min(0.25, dd / ds)))
                    self.heading = self.wrap_angle(target_heading + true_delta)
                    straight_samples.clear()
            else:
                straight_samples.clear()

            if step_count % 50 == 0:
                print(f"[Step {step_count}] R_true:{true_right_d:.3f} | dTheta:{math.degrees(delta_theta):+.1f}° | "
                      f"cmd(vL:{v_left:.3f}, vR:{v_right:.3f}) | act(wL:{w_l:.2f}, wR:{w_r:.2f})")

            self.set_wheel_velocities(v_left, v_right)

    # ------------------------------------------------------------------ A*
    def plan_astar(self, start_override=None, goal=GOAL_CELL):
        """Shortest route on the current map (unknown edges are treated as open)."""
        self.build_grid()
        start = start_cell if start_override is None else start_override
        frontier = [(0, 0, start)]
        came_from = {start: None}
        cost_so_far = {start: 0}
        sequence = 0

        while frontier:
            _, _, current = heapq.heappop(frontier)
            if current == goal:
                break
            cx, cy = current
            for bit, dx, dy in dirs:
                nxt = (cx + dx, cy + dy)
                if not (0 <= nxt[0] < num_cells and 0 <= nxt[1] < num_cells):
                    continue
                if self.grid[cx][cy] & bit or self.grid[nxt[0]][nxt[1]] & opp[bit]:
                    continue
                new_cost = cost_so_far[current] + 1
                if nxt not in cost_so_far or new_cost < cost_so_far[nxt]:
                    cost_so_far[nxt] = new_cost
                    heuristic = abs(goal[0] - nxt[0]) + abs(goal[1] - nxt[1])
                    sequence += 1
                    heapq.heappush(frontier, (new_cost + heuristic, sequence, nxt))
                    came_from[nxt] = current

        if goal not in came_from:
            return None

        route = []
        current = goal
        while current is not None:
            route.append(current)
            current = came_from[current]
        route.reverse()
        return route

    def route_verified(self, route):
        """True if every edge of `route` has been physically driven. Because A*
        treats unknown edges as open, a fully driven shortest route cannot be
        beaten by any unexplored route, so further exploration can't improve it."""
        if not route or len(route) < 2:
            return False
        for a, b in zip(route, route[1:]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            bit = E if dx == 1 else W if dx == -1 else N if dy == 1 else S
            if canonical_edge(a, bit) not in self.driven_edges:
                return False
        return True

    def _blocked_edge(self, cell, bit, target, distance, where):
        """Store a wall the robot is physically facing and count a replan."""
        self.set_wheel_velocities(0.0, 0.0)
        self.record_walls(max_map_dist=0.35)
        self.confirm_wall(cell, bit)
        self.build_grid()
        self.replan_count += 1
        print(f"A* found a wall {where} {cell} -> {target} "
              f"(front sensor {distance:.3f} m). Wall saved; replanning (#{self.replan_count}).")

    def follow_astar_path(self, goal=GOAL_CELL, base_speed=0.06, max_replans=40, learn=True):
        """Drive the A* route to `goal`, mapping as it goes. Any wall found on the
        route is saved permanently and the route is replanned from the current cell.
        Returns True if the goal cell is reached."""
        dt = self.sim.getSimulationTimeStep()
        self.replan_count = 0
        self.executed_route = [self.world_to_cell(self.x, self.y)]
        print(f"\nA* run toward {goal} from {self.executed_route[0]}.")

        while self.running:
            current_cell = self.world_to_cell(self.x, self.y)
            if current_cell == goal:
                self.set_wheel_velocities(0.0, 0.0)
                print(f"A* GOAL REACHED at {goal} after {self.sim_elapsed():.1f} s.")
                return True

            route = self.plan_astar(start_override=current_cell, goal=goal)
            if not route or len(route) < 2:
                self.set_wheel_velocities(0.0, 0.0)
                print(f"No A* route remains from {current_cell} to {goal}.")
                return False

            replanned = False
            for index in range(1, len(route)):
                previous = route[index - 1]
                target = route[index]
                dx_cell = target[0] - previous[0]
                dy_cell = target[1] - previous[1]
                bit = E if dx_cell == 1 else W if dx_cell == -1 else N if dy_cell == 1 else S

                # Heading 0 = map +Y, positive = left (CCW).
                target_heading = math.atan2(-dx_cell, dy_cell)
                self.rotate_to(target_heading, turn_speed=0.025)
                self.set_wheel_velocities(0.0, 0.0)
                if not self.running:
                    break

                # Look down the next edge before committing to it.
                hit, distance = self.read_sensor(self.front_sensor)
                if hit and distance <= PRECHECK_DIST:
                    self._blocked_edge(previous, bit, target, distance, "ahead of")
                    replanned = True
                    break

                start_x, start_y = cell_center(previous)
                direction_x, direction_y = float(dx_cell), float(dy_cell)
                steps = 0
                segment_done = False
                obstacle_found = False

                while self.running and steps < 2500:
                    self.sim.step()
                    self.update_odometry(dt)
                    steps += 1
                    if learn:
                        self.record_walls(max_map_dist=0.35)

                    hit, distance = self.read_sensor(self.front_sensor)
                    if hit and distance <= STOP_DIST:
                        here = self.world_to_cell(self.x, self.y)
                        if here == target:
                            # Wall is beyond the target cell: this move is done.
                            self.set_wheel_velocities(0.0, 0.0)
                            segment_done = True
                            break
                        self._blocked_edge(here, bit, target, distance, "while driving at")
                        obstacle_found = True
                        break

                    progress = ((self.x - start_x) * direction_x
                                + (self.y - start_y) * direction_y)
                    # Signed offset to the LEFT of the line joining the cell centers.
                    lateral = ((self.x - start_x) * -direction_y
                               + (self.y - start_y) * direction_x)
                    remaining = cell_size - progress
                    if remaining <= 0.018:
                        self.set_wheel_velocities(0.0, 0.0)
                        self.sim.step()
                        self.update_odometry(dt)
                        segment_done = True
                        break

                    # Steer back toward the center line (removes sideways drift).
                    correction = max(-0.35, min(0.35, 3.0 * lateral))
                    heading_error = self.wrap_angle(target_heading - correction - self.heading)
                    omega = max(-0.55, min(0.55, 2.8 * heading_error))
                    diff = max(-0.025, min(0.025, omega * self.b))
                    speed = min(base_speed, max(0.025, 1.5 * remaining))
                    self.set_wheel_velocities(speed - diff, speed + diff)

                self.set_wheel_velocities(0.0, 0.0)

                if obstacle_found:
                    replanned = True
                    break
                if not segment_done:
                    if self.running:
                        print(f"A* safety stop while moving from {previous} to {target}.")
                    return False

                actual_cell = self.world_to_cell(self.x, self.y)
                self.executed_route.append(actual_cell)
                if actual_cell == target:
                    self.driven_edges.add(canonical_edge(previous, bit))
                if actual_cell != target:
                    self.replan_count += 1
                    print(f"Expected {target} but estimated cell is {actual_cell}; replanning.")
                    replanned = True
                    break

            if not self.running:
                break
            if replanned and self.replan_count >= max_replans:
                self.set_wheel_velocities(0.0, 0.0)
                print("A* stopped after too many replans.")
                return False
            # Loop back: either replan, or the goal check at the top succeeds.

        self.set_wheel_velocities(0.0, 0.0)
        return False


def append_results_csv(row):
    """One row per program execution, so repeated runs can be compared (task 4)."""
    os.makedirs(OUTPUT_DIR, exist_ok=True)
    path = os.path.join(OUTPUT_DIR, "performance_log.csv")
    fields = ["timestamp", "run1_time_s", "run1_goal_first_seen_s"]
    for run in range(2, NUM_EXPLORATION_RUNS + 1):
        fields += [f"run{run}_time_s", f"run{run}_reached_goal", f"run{run}_replans_to_goal"]
    fields += ["exploration_runs_used", "total_explore_time_s", "astar_time_s", "astar_success",
               "astar_planned_moves", "astar_driven_moves", "astar_replans",
               "wall_clock_total_s"]
    new_file = not os.path.exists(path)
    with open(path, "a", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fields, restval="", extrasaction="ignore")
        if new_file:
            writer.writeheader()
        writer.writerow(row)
    print(f"Appended results to {path}")


if __name__ == '__main__':
    mouse = MicromouseController()
    print(f"Start cell: {start_cell} | Goal cell: {GOAL_CELL}")
    print(f"Map aligned to initial front-sensor direction: "
          f"{math.degrees(mouse.start_heading_world):.1f} deg in simulator XY")

    def handle_sigint(sig, frame):
        print("\nCtrl+C detected! Stopping the robot safely...")
        mouse.abort = True
        mouse.running = False
        mouse.set_wheel_velocities(0.0, 0.0)
    signal.signal(signal.SIGINT, handle_sigint)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    results = {"timestamp": stamp}
    explore_times = []
    wall_clock_start = time.time()

    try:
        # ---------------- EXPLORATION RUN 1: right-wall following ----------------
        print("\n========== EXPLORATION RUN 1: right-wall follow ==========")
        mouse.restart_simulation()
        mouse.follow_right_wall(target_dist=0.1, front_thresh=0.12,
                                right_open_thresh=0.2, base_speed=0.15,
                                stop_at_goal=EXPLORE_STOP_AT_GOAL)
        mouse.set_wheel_velocities(0.0, 0.0)
        if mouse.goal_found and RUN1_RETURN_TO_START and not mouse.abort:
            print("\nRun 1: goal reached -> driving back to the start cell with A*.")
            mouse.running = True
            back = mouse.follow_astar_path(goal=start_cell, base_speed=LEARNING_SPEED)
            print("Run 1: back at start." if back else "Run 1: could not return to start.")
        print("Run 1 complete.")
        t1 = mouse.sim_elapsed()
        explore_times.append(t1)
        results["run1_time_s"] = round(t1, 2)
        results["run1_goal_first_seen_s"] = (round(mouse.goal_time, 2)
                                             if mouse.goal_time is not None else "")
        plan1 = mouse.plan_astar()
        mouse.plot_grid(f"{stamp}_run1_map.png",
                        f"Exploration run 1 (right-wall follow) – {t1:.1f} s",
                        path=mouse.path_history, planned_route=plan1)
        mouse.plot_map(f"{stamp}_run1_sensor_hits.png", path=mouse.path_history,
                       title="Run 1 sensor hits & path")

        # ---------------- EXPLORATION RUNS 2..N: A* learning runs ----------------
        runs_used = 1
        for run in range(2, NUM_EXPLORATION_RUNS + 1):
            if mouse.abort:
                break
            if (STOP_WHEN_CONVERGED and runs_used >= MIN_EXPLORATION_RUNS
                    and mouse.route_verified(mouse.plan_astar())):
                print(f"\nMap converged after {runs_used} exploration runs: every edge of the "
                      f"shortest route has been driven. Skipping the remaining runs.")
                break
            runs_used += 1
            print(f"\n========== EXPLORATION RUN {run}: A* learning run ==========")
            mouse.restart_simulation()
            plan_before = mouse.plan_astar()
            reached = mouse.follow_astar_path(goal=GOAL_CELL, base_speed=LEARNING_SPEED)
            replans_out = mouse.replan_count
            if reached and RETURN_TO_START and mouse.running:
                mouse.follow_astar_path(goal=start_cell, base_speed=LEARNING_SPEED)
            tk = mouse.sim_elapsed()
            explore_times.append(tk)
            results[f"run{run}_time_s"] = round(tk, 2)
            results[f"run{run}_reached_goal"] = reached
            results[f"run{run}_replans_to_goal"] = replans_out
            plan_after = mouse.plan_astar()
            mouse.plot_grid(f"{stamp}_run{run}_map.png",
                            f"Exploration run {run} (A* learning) – {tk:.1f} s, "
                            f"{replans_out} replans on way to goal",
                            path=mouse.path_history, planned_route=plan_after)

        results["exploration_runs_used"] = runs_used
        results["total_explore_time_s"] = round(sum(explore_times), 2)

        # ---------------- FINAL TIMED A* RUN ----------------
        if not mouse.abort:
            print("\n========== FINAL A* SPEED RUN ==========")
            mouse.restart_simulation()
            planned = mouse.plan_astar()
            if not planned:
                print("No A* route from start to goal on the learned map.")
                results["astar_success"] = False
            else:
                print("Planned route: " + " -> ".join(str(c) for c in planned))
                success = mouse.follow_astar_path(goal=GOAL_CELL, base_speed=SPEED_RUN_SPEED)
                t_astar = mouse.sim_elapsed()
                results["astar_time_s"] = round(t_astar, 2)
                results["astar_success"] = success
                results["astar_planned_moves"] = len(planned) - 1
                results["astar_driven_moves"] = len(mouse.executed_route) - 1
                results["astar_replans"] = mouse.replan_count
                if mouse.replan_count:
                    print(f"NOTE: the speed run needed {mouse.replan_count} replans, so the "
                          f"exploration map was still incomplete on that route.")
                final_route = mouse.plan_astar()  # shortest route on the final map
                mouse.plot_grid(f"{stamp}_astar_run.png",
                                f"A* run – {'GOAL' if success else 'FAILED'} in {t_astar:.1f} s "
                                f"({mouse.replan_count} replans)",
                                path=mouse.path_history, planned_route=final_route,
                                executed_route=mouse.executed_route)

    except KeyboardInterrupt:
        print("\nInterrupted by user.")
    finally:
        try:
            mouse.set_wheel_velocities(0.0, 0.0)
            if mouse.sim.getSimulationState() != mouse.sim.simulation_stopped:
                mouse.sim.stopSimulation()
                while mouse.sim.getSimulationState() != mouse.sim.simulation_stopped:
                    time.sleep(0.01)
            mouse.sim.setStepping(False)
        except Exception as cleanup_error:
            print(f"Cleanup warning: {cleanup_error}")
        print("Simulation stopped cleanly.")

    results["wall_clock_total_s"] = round(time.time() - wall_clock_start, 1)

    print("\n================ PERFORMANCE SUMMARY ================")
    for key, value in results.items():
        print(f"  {key:28s} {value}")
    append_results_csv(results)

    if SHOW_PLOTS_AT_END and matplotlib.get_backend().lower() != 'agg':
        plt.show()