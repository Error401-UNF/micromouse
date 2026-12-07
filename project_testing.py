import math
import os
import subprocess
import heapq
import matplotlib
import matplotlib.pyplot as plt
import signal
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

# 8x8 cells
# walls: .05m width, .5m length
# cells: .5x.5

cell_size = 0.5
num_cells = 8

# Odometry frame: +x = the robot's initial forward direction, +y = its left.
# start_cell is the (cx, cy) index of the cell the robot starts in (at its center).
#   - maze extends to the robot's LEFT  (+y):  start_cell = (0, 0)
#   - maze extends to the robot's RIGHT (-y):  start_cell = (0, num_cells - 1)
# If the grid plot shows walls piled outside the 8x8 box or missing, change this.
start_cell = (0, 0)

# Goal = 7 cells straight ahead of the start (far end of the start's side of the maze).
GOAL_CELL = (start_cell[0]+3, start_cell[1]+4)

# A* run settings
TURN_SPEED = 0.075

ASTAR_SPEED = 0.15     # m/s while following the A* route //originally 0.06
PRECHECK_DIST = 0.30   # front reading (m) at a cell center that means "wall on the next edge"
STOP_DIST = 0.12       # emergency front stop while driving (m)

# Wall bitmask: one bit per side of a cell
N, E, S, W = 1, 2, 4, 8
opp = {N: S, E: W, S: N, W: E}
# index = angle / 90deg, counter-clockwise from +x (matches the heading convention)
dirs = [(E, 1, 0), (N, 0, 1), (W, -1, 0), (S, 0, -1)]

wall, free = 0, 1


def cell_center(cell):
    """Center of a cell in the odometry frame."""
    cx, cy = cell
    return ((cx - start_cell[0]) * cell_size,
            (cy - start_cell[1]) * cell_size)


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
        self.b = (0.112 / 2.0)   # 0.028 m
        self.R = 0.030           # 0.015 m
        self.e = 0.01            # 0.005 m

        # Internal odometry state
        self.x = 0.0
        self.y = 0.0
        self.heading = 0.0
        self.dist_traveled = 0.0
        self.running = True
        self.is_turning = False

        # Mapping & trace storage
        self.path_history = [(0.0, 0.0)]
        self.wall_points = {'front': [], 'left': [], 'right': []}

        self.grid = [[0 for _ in range(num_cells)] for _ in range(num_cells)]
        self.votes = {}
        self.visited = set()

        # A* state
        self.confirmed_walls = set()   # edges the robot physically stopped at (never forgotten)
        self.executed_route = []       # cells actually driven by the A* run
        self.replan_count = 0

        # Read static CAD mount offsets of sensors relative to robot center (x=forward, y=left)
        # (Not global position-just the fixed physical ruler offset on the chassis)
        self.sensor_mounts = {
            'front': (self.front_sensor, self.sim.getObjectPosition(self.front_sensor, self.robot_position)[:2], 0.0),
            'left':  (self.left_sensor,  self.sim.getObjectPosition(self.left_sensor,  self.robot_position)[:2], math.pi / 2.0),
            'right': (self.right_sensor, self.sim.getObjectPosition(self.right_sensor, self.robot_position)[:2], -math.pi / 2.0),
        }

    # ------------------------------------------------------------------ basics
    def wrap_angle(self, angle):
        return (angle + math.pi) % (2.0 * math.pi) - math.pi

    def set_wheel_velocities(self, v_left, v_right):
        self.sim.setJointTargetVelocity(self.left_wheel, v_left / self.R)
        self.sim.setJointTargetVelocity(self.right_wheel, v_right / self.R)

    def read_sensor(self, handle):
        res, dist, _, _, _ = self.sim.readProximitySensor(handle)
        return (res > 0), (dist if res > 0 else 999.0)

    def update_odometry(self, dt):
        w_l = self.sim.getJointVelocity(self.left_wheel)
        w_r = self.sim.getJointVelocity(self.right_wheel)

        omega = self.R * (w_r - w_l) / (2.0 * self.b)
        v_linear = 0.5 * self.R * (w_l + w_r)

        mid_heading = self.heading + 0.5 * omega * dt
        self.x += v_linear * math.cos(mid_heading) * dt
        self.y += v_linear * math.sin(mid_heading) * dt
        self.heading = self.wrap_angle(self.heading + omega * dt)
        self.dist_traveled += abs(v_linear) * dt
        self.path_history.append((self.x, self.y))
        return w_l, w_r

    # ------------------------------------------------------------------ mapping
    def world_to_cell(self, wx, wy):
        """Odometry-frame (x, y) -> integer cell index (cx, cy)."""
        cx = start_cell[0] + math.floor((wx + cell_size / 2.0) / cell_size)
        cy = start_cell[1] + math.floor((wy + cell_size / 2.0) / cell_size)
        return cx, cy

    def set_wall(self, cx, cy, bit):
        """Set a wall on one side of a cell AND the matching side of its neighbor."""
        _, dx, dy = next(d for d in dirs if d[0] == bit)
        if 0 <= cx < num_cells and 0 <= cy < num_cells:
            self.grid[cx][cy] |= bit
        nx, ny = cx + dx, cy + dy
        if 0 <= nx < num_cells and 0 <= ny < num_cells:
            self.grid[nx][ny] |= opp[bit]

    def vote(self, cell, bit, kind):
        """Add evidence for/against a wall on side `bit` of `cell`.
        Every physical edge is stored once (as the N or E edge of one cell),
        so evidence from both sides of an edge is combined."""
        cx, cy = cell
        if bit in (W, S):
            _, dx, dy = next(d for d in dirs if d[0] == bit)
            cx, cy, bit = cx + dx, cy + dy, opp[bit]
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
        hit_dist is None when the sensor saw nothing within max_dist.
        """
        k_float = ray_world_angle / (math.pi / 2.0)
        k = round(k_float)
        if abs(k_float - k) * 90.0 > 10.0:   # not axis-aligned (e.g. mid-turn): ignore
            return
        bit, dx, dy = dirs[k % 4]
        ux, uy = math.cos(ray_world_angle), math.sin(ray_world_angle)

        # Length of ray that passed through free space (stop short of the wall face)
        free_len = (hit_dist - 0.04) if hit_dist is not None else max_dist

        prev = self.world_to_cell(sx, sy)
        s = step
        while s <= free_len:
            cur = self.world_to_cell(sx + s * ux, sy + s * uy)
            if cur != prev:
                if (cur[0] - prev[0], cur[1] - prev[1]) == (dx, dy):
                    self.vote(prev, bit, free)   # ray crossed this edge -> no wall
                prev = cur
            s += step

        if hit_dist is not None:
            cell = self.world_to_cell(sx + free_len * ux, sy + free_len * uy)
            self.vote(cell, bit, wall)

    def build_grid(self, min_wall_votes=10, ratio=2.0):
        """Turn accumulated votes into the wall bitmask grid.
        An edge is a wall if it has enough wall hits AND they clearly
        outnumber the free passes through it. Confirmed walls are always added."""
        self.grid = [[0 for _ in range(num_cells)] for _ in range(num_cells)]
        for (cx, cy, bit), (w, f) in self.votes.items():
            if w >= min_wall_votes and w > ratio * f:
                self.set_wall(cx, cy, bit)
        for (cx, cy, bit) in self.confirmed_walls:
            self.set_wall(cx, cy, bit)

    def record_walls(self, max_map_dist=0.35):
        """Projects valid hits from all 3 sensors into estimated world (x, y) coordinates
        and records them both as raw points and as cell-edge votes."""
        self.path_history.append((self.x, self.y))
        self.visited.add(self.world_to_cell(self.x, self.y))

        cos_h = math.cos(self.heading)
        sin_h = math.sin(self.heading)

        for name, (handle, (mx, my), ray_angle) in self.sensor_mounts.items():
            hit, dist = self.read_sensor(handle)
            in_range = hit and dist <= max_map_dist

            if in_range:
                # Hit location in robot body frame
                bx = mx + dist * math.cos(ray_angle)
                by = my + dist * math.sin(ray_angle)

                # Rotate & translate into estimated world frame
                wx = self.x + (bx * cos_h - by * sin_h)
                wy = self.y + (bx * sin_h + by * cos_h)
                self.wall_points[name].append((wx, wy))

            # World position of the sensor itself
            sx = self.x + (mx * cos_h - my * sin_h)
            sy = self.y + (mx * sin_h + my * cos_h)
            self.mark_ray(sx, sy, self.heading + ray_angle,
                          dist if in_range else None, max_map_dist)

    # ------------------------------------------------------------------ plotting
    def _save_and_show(self, filename, show=True):
        plt.tight_layout()
        plt.savefig(filename, dpi=150)
        print(f"Saved map to {os.path.abspath(filename)}")

        if not show:
            plt.close()
            return
        if matplotlib.get_backend().lower() == 'agg':
            subprocess.Popen(['xdg-open', filename])
        else:
            plt.show()

    def draw_edge(self, ax, cx, cy, bit, **style):
        """Draw one side of cell (cx, cy) in the odometry frame."""
        x0 = (cx - start_cell[0] - 0.5) * cell_size
        y0 = (cy - start_cell[1] - 0.5) * cell_size
        xs, ys = {
            N: ([x0, x0 + cell_size], [y0 + cell_size] * 2),
            S: ([x0, x0 + cell_size], [y0] * 2),
            E: ([x0 + cell_size] * 2, [y0, y0 + cell_size]),
            W: ([x0] * 2,        [y0, y0 + cell_size]),
        }[bit]
        ax.plot(xs, ys, **style)

    def plot_map(self, filename="maze_map.png"):
        """Renders the estimated robot trajectory and all detected wall points."""
        fig, ax = plt.subplots(figsize=(8, 8))

        colors = {'right': '#1f77b4', 'left': '#2ca02c', 'front': '#ff7f0e'}
        for name, pts in self.wall_points.items():
            if pts:
                xs, ys = zip(*pts)
                ax.scatter(xs, ys, s=6, c=colors[name], alpha=0.75, label=f'{name.capitalize()} sensor walls')

        if self.path_history:
            px, py = zip(*self.path_history)
            ax.plot(px, py, color='black', linewidth=1.5, label='Estimated path')
            ax.scatter([px[0]], [py[0]], color='lime', edgecolors='black', s=80, zorder=5, label='Start (0, 0)')
            ax.scatter([px[-1]], [py[-1]], color='red', edgecolors='black', s=80, zorder=5, label='Loop Stop')

        ax.set_aspect('equal', adjustable='box')
        ax.set_title('Micromouse Odometry Trace & 3-Sensor Wall Map')
        ax.set_xlabel('Estimated X (m)')
        ax.set_ylabel('Estimated Y (m)')
        ax.grid(True, linestyle='--', alpha=0.4)
        ax.legend(loc='best')
        self._save_and_show(filename)

    def plot_grid(self, filename="maze_grid.png", show_debug=True,
                  min_wall_votes=10, ratio=2.0, planned_route=None,
                  executed_route=None, title='Cell-based wall grid', show=True):
        """
        Builds the wall grid from votes and draws it.
        Black lines    = accepted walls (votes + confirmed walls)
        Light blue     = cells the robot drove through
        Orange dashed  = edges with wall votes that did NOT pass the threshold (debug)
        Small dots     = raw sensor hit points (debug)
        Magenta        = A* route planned on this map
        Purple dashed  = cells the A* run actually drove (if different from magenta)
        """
        self.build_grid(min_wall_votes=min_wall_votes, ratio=ratio)

        fig, ax = plt.subplots(figsize=(8, 8))

        for cx in range(num_cells):
            for cy in range(num_cells):
                x0 = (cx - start_cell[0] - 0.5) * cell_size
                y0 = (cy - start_cell[1] - 0.5) * cell_size
                if (cx, cy) == GOAL_CELL:
                    face, edge_col, lw = '#fde68a', 'goldenrod', 2.0
                else:
                    face = '#dbeafe' if (cx, cy) in self.visited else 'none'
                    edge_col, lw = 'lightgray', 0.8
                ax.add_patch(plt.Rectangle((x0, y0), cell_size, cell_size, facecolor=face,
                                           edgecolor=edge_col, linewidth=lw))
                for bit in (N, E, S, W):
                    if self.grid[cx][cy] & bit:
                        self.draw_edge(ax, cx, cy, bit, color='k', lw=3)

        if show_debug:
            # Edges that got wall votes but were rejected
            for (cx, cy, bit), (w, f) in self.votes.items():
                accepted = (w >= min_wall_votes and w > ratio * f)
                if w > 0 and not accepted and (cx, cy, bit) not in self.confirmed_walls:
                    self.draw_edge(ax, cx, cy, bit, color='orange', lw=1.5, ls='--')
            # Raw hit points
            for pts in self.wall_points.values():
                if pts:
                    xs, ys = zip(*pts)
                    ax.scatter(xs, ys, s=3, c='tab:red', alpha=0.4)

        px, py = zip(*self.path_history)
        ax.plot(px, py, color='tab:red', lw=1, alpha=0.6, label='Estimated path')

        if planned_route:
            pts = [cell_center(c) for c in planned_route]
            ax.plot([p[0] for p in pts], [p[1] for p in pts], color='magenta',
                    linewidth=3, marker='o', markersize=4, alpha=0.85,
                    label=f'A* route ({len(planned_route) - 1} moves)')

        if executed_route and executed_route != planned_route:
            pts = [cell_center(c) for c in executed_route]
            ax.plot([p[0] for p in pts], [p[1] for p in pts], color='tab:purple',
                    linewidth=2, ls='--', marker='s', markersize=3,
                    label=f'Cells A* actually drove ({len(executed_route) - 1} moves)')

        sx, sy = cell_center(start_cell)
        ax.scatter([sx], [sy], marker='o', color='lime', edgecolors='black',
                   s=90, zorder=10, label='Start cell')
        gx, gy = cell_center(GOAL_CELL)
        ax.scatter([gx], [gy], marker='*', color='gold', edgecolors='black',
                   s=180, zorder=10, label=f'Goal {GOAL_CELL}')

        x_lo = -(start_cell[0] + 0.5) * cell_size
        y_lo = -(start_cell[1] + 0.5) * cell_size
        ax.set_xlim(x_lo - 0.1, x_lo + num_cells * cell_size + 0.1)
        ax.set_ylim(y_lo - 0.1, y_lo + num_cells * cell_size + 0.1)
        ax.set_aspect('equal', adjustable='box')
        ax.set_title(title)
        ax.set_xlabel('Estimated X (m)')
        ax.set_ylabel('Estimated Y (m)')
        ax.legend(loc='upper right')
        self._save_and_show(filename, show=show)

    # ------------------------------------------------------------------ motion
    def rotate_by(self, target_delta_rad, turn_speed=TURN_SPEED, max_turn_map_dist=0.20):
        """
        Positive target_delta_rad = LEFT turn (vR > vL).
        Negative target_delta_rad = RIGHT turn (vL > vR).
        """
        self.is_turning = True
        try:
            direction = 1 if target_delta_rad > 0 else -1
            self.set_wheel_velocities(-direction * turn_speed, direction * turn_speed)

            scan_log = []
            dt = self.sim.getSimulationTimeStep()

            # Accumulate the rotation step by step. Comparing the WRAPPED angle
            # (heading - start) can never exceed 180 deg, so a U-turn would never end.
            turned = 0.0
            last_heading = self.heading
            turn_steps = 0
            while (self.running and turn_steps < 5000
                   and abs(turned) < abs(target_delta_rad)):
                turn_steps += 1

                remaining = abs(target_delta_rad) - abs(turned)
                s = max(0.02, min(turn_speed, 4.0 * remaining * self.b))
                self.set_wheel_velocities(-direction * s, direction * s)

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

            # Stop and integrate the final braking step so overshoot is tracked accurately
            self.set_wheel_velocities(0.0, 0.0)
            self.sim.step()
            self.update_odometry(dt)
            self.record_walls(max_map_dist=max_turn_map_dist)
            return scan_log
        finally:
            self.is_turning = False

    def rotate_to(self, target_angle_rad, turn_speed=TURN_SPEED):
        """Rotates to an absolute wrapped target heading, canceling any pre-turn angle error."""
        delta = self.wrap_angle(target_angle_rad - self.heading)
        if abs(delta) > math.radians(0.5):
            self.rotate_by(delta, turn_speed=turn_speed)

    def follow_right_wall(self, target_dist=0.06, front_thresh=0.085, right_open_thresh=0.14, base_speed=0.03):
        dt = self.sim.getSimulationTimeStep()
        ninety_deg = math.pi / 2.0
        target_heading = round(self.heading / ninety_deg) * ninety_deg
        start_heading = target_heading

        # Overdamped gains for base_speed=0.03: smooth convergence without weaving
        kp = 1.2
        k_theta = 1.8
        step_count = 0
        straight_samples = []

        while self.running:
            self.sim.step()
            w_l, w_r = self.update_odometry(dt)
            step_count += 1

            # Record path and wall hits when not spinning rapidly in place
            if not self.is_turning:
                self.record_walls(max_map_dist=0.35)

            # Stop once we complete a full loop back to the starting zone & heading
            dist_from_start = math.hypot(self.x, self.y)
            heading_from_start = abs(self.wrap_angle(self.heading - start_heading))
            if (self.dist_traveled > 2.0
                    and self.world_to_cell(self.x, self.y) == start_cell
                    and heading_from_start < math.radians(35)):
                print(f"\n[Step {step_count}] FULL LOOP DETECTED! "
                      f"Traveled: {self.dist_traveled:.2f}m | End pos: ({self.x:.3f}, {self.y:.3f})")
                self.set_wheel_velocities(0.0, 0.0)
                break

            front_hit, front_d = self.read_sensor(self.front_sensor)
            right_hit, right_d = self.read_sensor(self.right_sensor)
            delta_theta = self.wrap_angle(self.heading - target_heading)
            true_right_d = right_d * math.cos(delta_theta) if right_hit else 999.0

            # 1. Front wall check -> Square up to +90 degrees LEFT
            if front_hit and front_d <= front_thresh:
                print(f"[Step {step_count}] FRONT wall ({front_d:.3f}m) -> Turning 90° LEFT")
                self.set_wheel_velocities(0.0, 0.0)
                self.sim.step()
                self.update_odometry(dt)

                target_heading = self.wrap_angle(target_heading + ninety_deg)
                self.rotate_to(target_heading, turn_speed=TURN_SPEED)
                straight_samples.clear()
                print(f"   -> Turn complete. Target: {math.degrees(target_heading):.1f}° | Actual: {math.degrees(self.heading):.1f}°")
                continue

            # 2. Right opening / bend check -> Wall disappeared OR jumped past right_open_thresh
            if (not right_hit) or (true_right_d > right_open_thresh):
                print(f"[Step {step_count}] RIGHT OPENING (hit={right_hit}, R_true={true_right_d:.3f}m) -> Clearing & turning RIGHT")

                # Clear the corner (~4.5 cm forward) before pivoting right
                start_s = self.dist_traveled
                self.set_wheel_velocities(base_speed, base_speed)
                while self.running and (self.dist_traveled - start_s) < 0.045:
                    self.sim.step()
                    self.update_odometry(dt)
                    f_hit, f_d = self.read_sensor(self.front_sensor)
                    if f_hit and f_d <= front_thresh:
                        break

                self.set_wheel_velocities(0.0, 0.0)
                target_heading = self.wrap_angle(target_heading - ninety_deg)
                self.rotate_to(target_heading, turn_speed=TURN_SPEED)
                straight_samples.clear()
                print(f"   -> Right turn complete. Target: {math.degrees(target_heading):.1f}° | Actual: {math.degrees(self.heading):.1f}°")

                # Drive forward until a close right wall (< right_open_thresh) is re-acquired
                while self.running:
                    self.sim.step()
                    self.update_odometry(dt)

                    f_hit, f_d = self.read_sensor(self.front_sensor)
                    r_hit, r_d = self.read_sensor(self.right_sensor)
                    if (r_hit and r_d < right_open_thresh) or (f_hit and f_d <= front_thresh):
                        print(f"   -> Re-acquired! (r_d={r_d:.3f}m, f_d={f_d:.3f}m)")
                        break
                    self.set_wheel_velocities(base_speed, base_speed)
                continue

            # 3. Continuous right wall -> Pure PD lateral + odometry heading control
            dist_error = target_dist - true_right_d
            omega = (kp * dist_error) - (k_theta * delta_theta)

            max_diff = 0.35 * base_speed
            diff = max(-max_diff, min(max_diff, omega * self.b))

            v_left = base_speed - diff
            v_right = base_speed + diff

            # Passive straightaway drift reset: only sample when NOT actively steering (omega ~ 0)
            if abs(v_right - v_left) < 0.002:
                straight_samples.append((self.dist_traveled, true_right_d))
                if (self.dist_traveled - straight_samples[0][0]) >= 0.08:
                    s0, d0 = straight_samples[0]
                    ds = self.dist_traveled - s0
                    dd = true_right_d - d0

                    # True physical angle relative to wall when moving straight
                    true_delta = math.asin(max(-0.25, min(0.25, dd / ds)))
                    old_err = math.degrees(delta_theta)
                    self.heading = self.wrap_angle(target_heading + true_delta)
                    straight_samples.clear()
                    print(f"   [Drift Reset] Re-anchored heading: {old_err:+.1f}° -> {math.degrees(true_delta):+.1f}°")
            else:
                straight_samples.clear()

            if step_count % 5 == 0:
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

    def _blocked_edge(self, cell, bit, target, distance, where):
        """Store a wall the robot is physically facing and count a replan."""
        self.set_wheel_velocities(0.0, 0.0)
        self.record_walls(max_map_dist=0.35)
        self.confirm_wall(cell, bit)
        self.build_grid()
        self.replan_count += 1
        print(f"A* found a wall {where} {cell} -> {target} "
              f"(front sensor {distance:.3f} m). Wall saved; replanning (#{self.replan_count}).")

    def follow_astar_path(self, goal=GOAL_CELL, base_speed=ASTAR_SPEED, max_replans=40,
                          learn=True, turn_speed=0.025):
        """Drive the A* route to `goal`, mapping as it goes.

        Consecutive cells in the same direction are driven as ONE straight run, so the
        robot only slows down at the end of the run (where it must turn or stop), not
        at every cell center. Any wall found on the route is saved permanently and the
        route is replanned from the current cell. Returns True if the goal is reached."""
        dt = self.sim.getSimulationTimeStep()
        self.replan_count = 0
        self.executed_route = [self.world_to_cell(self.x, self.y)]
        print(f"\nA* run toward {goal} from {self.executed_route[0]}.")

        # Emergency-stop distance grows a little with speed (longer braking distance).
        stop_dist = STOP_DIST + 0.2 * base_speed

        while self.running:
            current_cell = self.world_to_cell(self.x, self.y)
            if current_cell == goal:
                self.set_wheel_velocities(0.0, 0.0)
                print(f"A* GOAL REACHED at {goal}.")
                return True

            route = self.plan_astar(start_override=current_cell, goal=goal)
            if not route or len(route) < 2:
                self.set_wheel_velocities(0.0, 0.0)
                print(f"No A* route remains from {current_cell} to {goal}.")
                return False

            replanned = False
            index = 1
            while index < len(route):
                previous = route[index - 1]
                dx_cell = route[index][0] - previous[0]
                dy_cell = route[index][1] - previous[1]

                # Extend the run while the route keeps heading the same way.
                last = index
                while (last + 1 < len(route)
                       and route[last + 1][0] - route[last][0] == dx_cell
                       and route[last + 1][1] - route[last][1] == dy_cell):
                    last += 1
                target = route[last]                         # end of the straight run
                run_length = (last - index + 1) * cell_size  # meters to drive
                bit = E if dx_cell == 1 else W if dx_cell == -1 else N if dy_cell == 1 else S

                # Odometry frame: heading 0 = +x, positive = left (CCW).
                target_heading = math.atan2(dy_cell, dx_cell)
                self.rotate_to(target_heading, turn_speed=turn_speed)
                self.set_wheel_velocities(0.0, 0.0)
                if not self.running:
                    break

                # Look down the first edge before committing to it.
                hit, distance = self.read_sensor(self.front_sensor)
                if hit and distance <= PRECHECK_DIST:
                    self._blocked_edge(previous, bit, route[index], distance, "ahead of")
                    replanned = True
                    break

                start_x, start_y = cell_center(previous)
                direction_x, direction_y = float(dx_cell), float(dy_cell)
                steps = 0
                segment_done = False
                obstacle_found = False
                max_steps = 2500 * (last - index + 1)

                while self.running and steps < max_steps:
                    self.sim.step()
                    self.update_odometry(dt)
                    steps += 1
                    if learn:
                        self.record_walls(max_map_dist=0.35)

                    here = self.world_to_cell(self.x, self.y)
                    if here != self.executed_route[-1]:
                        self.executed_route.append(here)

                    hit, distance = self.read_sensor(self.front_sensor)
                    if hit and distance <= stop_dist:
                        if here == target:
                            # Wall is beyond the end of the run: this run is done.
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
                    remaining = run_length - progress     # distance to the END of the run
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
                    # Full speed along the run; only brake near the END of the whole run.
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
                if actual_cell != self.executed_route[-1]:
                    self.executed_route.append(actual_cell)
                if actual_cell != target:
                    self.replan_count += 1
                    print(f"Expected {target} but estimated cell is {actual_cell}; replanning.")
                    replanned = True
                    break

                index = last + 1    # continue with the next straight run

            if not self.running:
                break
            if replanned and self.replan_count >= max_replans:
                self.set_wheel_velocities(0.0, 0.0)
                print("A* stopped after too many replans.")
                return False
            # Loop back: either replan, or the goal check at the top succeeds.

        self.set_wheel_velocities(0.0, 0.0)
        return False


if __name__ == '__main__':
    mouse = MicromouseController()

    def handle_sigint(sig, frame):
        print("\nCtrl+C detected! Finishing current step and shutting down cleanly...")
        mouse.running = False
    signal.signal(signal.SIGINT, handle_sigint)

    if mouse.sim.getSimulationState() != mouse.sim.simulation_stopped:
        mouse.sim.stopSimulation()
        while mouse.sim.getSimulationState() != mouse.sim.simulation_stopped:
            pass

    mouse.sim.setStepping(True)
    mouse.sim.startSimulation()
    mouse.set_wheel_velocities(0.0, 0.0)
    mouse.sim.step()

    try:
        # ---- Phase 1: explore with the right-wall follower (unchanged) ----
        mouse.follow_right_wall(target_dist=0.1, front_thresh=0.12, right_open_thresh=0.2, base_speed=0.18)#originally 0.08
        mouse.set_wheel_velocities(0.0, 0.0)

        # Save the map as learned by wall following alone (not shown, just saved)
        mouse.plot_grid("maze_grid_explored.png", show=False,
                        planned_route=mouse.plan_astar(),
                        title='Map after right-wall exploration')

        # ---- Phase 2: A* to the goal, learning walls and replanning as needed ----
        if mouse.running:
            reached = mouse.follow_astar_path(goal=GOAL_CELL, base_speed=ASTAR_SPEED)
            print("A* run finished: " + ("goal reached." if reached else "goal NOT reached."))
    finally:
        cleanup_client = RemoteAPIClient()
        cleanup_sim = cleanup_client.require('sim')
        cleanup_sim.setJointTargetVelocity(mouse.left_wheel, 0.0)
        cleanup_sim.setJointTargetVelocity(mouse.right_wheel, 0.0)
        cleanup_sim.setStepping(False)
        cleanup_sim.stopSimulation()
        print("Simulation stopped cleanly.")

    # Final map with the best route on it (and the cells A* actually drove)
    mouse.plot_grid("maze_grid.png", planned_route=mouse.plan_astar(),
                    executed_route=mouse.executed_route,
                    title='Cell-based wall grid + A* route')   # close this window to see the raw point map next
    mouse.plot_map()