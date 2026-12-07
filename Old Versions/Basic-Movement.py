import math
import os
import subprocess
import matplotlib
import matplotlib.pyplot as plt
import signal
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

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

        # Read static CAD mount offsets of sensors relative to robot center (x=forward, y=left)
        # (Not global position—just the fixed physical ruler offset on the chassis)
        self.sensor_mounts = {
            'front': (self.front_sensor, self.sim.getObjectPosition(self.front_sensor, self.robot_position)[:2], 0.0),
            'left':  (self.left_sensor,  self.sim.getObjectPosition(self.left_sensor,  self.robot_position)[:2], math.pi / 2.0),
            'right': (self.right_sensor, self.sim.getObjectPosition(self.right_sensor, self.robot_position)[:2], -math.pi / 2.0),
        }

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

    def rotate_by(self, target_delta_rad, turn_speed=0.025, max_turn_map_dist=0.20):
        """
        Positive target_delta_rad = LEFT turn (vR > vL).
        Negative target_delta_rad = RIGHT turn (vL > vR).
        """
        self.is_turning = True
        try:
            start_heading = self.heading
            direction = 1 if target_delta_rad > 0 else -1
            self.set_wheel_velocities(-direction * turn_speed, direction * turn_speed)
            
            scan_log = []
            dt = self.sim.getSimulationTimeStep()

            while self.running and abs(self.wrap_angle(self.heading - start_heading)) < abs(target_delta_rad):
                self.sim.step()
                self.update_odometry(dt)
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

    def rotate_to(self, target_angle_rad, turn_speed=0.025):
        """Rotates to an absolute wrapped target heading, canceling any pre-turn angle error."""
        delta = self.wrap_angle(target_angle_rad - self.heading)
        if abs(delta) > math.radians(0.5):
            self.rotate_by(delta, turn_speed=turn_speed)

    def record_walls(self, max_map_dist=0.35):
        """Projects valid hits from all 3 sensors into estimated world (x, y) coordinates."""
        self.path_history.append((self.x, self.y))
        cos_h = math.cos(self.heading)
        sin_h = math.sin(self.heading)

        for name, (handle, (mx, my), ray_angle) in self.sensor_mounts.items():
            hit, dist = self.read_sensor(handle)
            if hit and dist <= max_map_dist:
                # Hit location in robot body frame
                bx = mx + dist * math.cos(ray_angle)
                by = my + dist * math.sin(ray_angle)
                
                # Rotate & translate into estimated world frame
                wx = self.x + (bx * cos_h - by * sin_h)
                wy = self.y + (bx * sin_h + by * cos_h)
                self.wall_points[name].append((wx, wy))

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
        plt.tight_layout()

        plt.savefig(filename, dpi=150)
        print(f"Saved map to {os.path.abspath(filename)}")

        if matplotlib.get_backend().lower() == 'agg':
            subprocess.Popen(['xdg-open', filename])
        else:
            plt.show()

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
            if self.dist_traveled > 0.60 and dist_from_start < 0.07 and heading_from_start < math.radians(35):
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
                print(f"[Step {step_count}] FRONT WALL ({front_d:.3f}m) -> Turning 90° LEFT")
                self.set_wheel_velocities(0.0, 0.0)
                self.sim.step()
                self.update_odometry(dt)
                
                target_heading = self.wrap_angle(target_heading + ninety_deg)
                self.rotate_to(target_heading, turn_speed=0.025)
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
                self.rotate_to(target_heading, turn_speed=0.025)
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
        # mouse.calibrate_angle()
        mouse.follow_right_wall(target_dist=0.1, front_thresh=0.12, right_open_thresh=0.2, base_speed=0.08)
    finally:
        cleanup_client = RemoteAPIClient()
        cleanup_sim = cleanup_client.require('sim')
        cleanup_sim.setJointTargetVelocity(mouse.left_wheel, 0.0)
        cleanup_sim.setJointTargetVelocity(mouse.right_wheel, 0.0)
        cleanup_sim.setStepping(False)
        cleanup_sim.stopSimulation()
        print("Simulation stopped cleanly.")

    mouse.plot_map()