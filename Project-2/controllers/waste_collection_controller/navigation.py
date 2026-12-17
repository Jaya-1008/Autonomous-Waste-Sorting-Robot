"""
navigation.py  -  occupancy grid, A*, body-frame PID driving, rotation.

Your working A* (8-connected, no corner cutting, 0.1 m cells) and PID
(KP/KI/KD) are kept.  Two necessary corrections:
  * world-frame velocity is now rotated into the ROBOT frame before it is
    sent to the wheels (the old code only worked while heading was ~0).
  * a gentle heading-hold keeps the heading steady while translating.
"""
import math
import heapq
from config import *


def normalize_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Base:
    """The omnidirectional YouBot platform."""

    def __init__(self, robot, node, time_step):
        self.robot, self.node, self.dt = robot, node, time_step
        self.wheels = []
        for n in ("wheel1", "wheel2", "wheel3", "wheel4"):
            w = robot.getDevice(n)
            w.setPosition(float("inf"))
            w.setVelocity(0.0)
            self.wheels.append(w)
        self.rot_sign = None
        self.max_wheel = MAX_WHEEL_SPEED   # experiments raise this
        self.wheel_filter = None           # experiments plug the wheel-slip model in here
        self.t_field = node.getField("translation")

    # ---------- pose helpers ----------
    def position(self):
        p = self.t_field.getSFVec3f()
        return p[0], p[1], p[2]

    def heading(self):
        m = self.node.getOrientation()
        return math.atan2(m[3], m[0])

    def local_to_world(self, p):
        m, o = self.node.getOrientation(), self.position()
        return (o[0] + m[0] * p[0] + m[1] * p[1] + m[2] * p[2],
                o[1] + m[3] * p[0] + m[4] * p[1] + m[5] * p[2],
                o[2] + m[6] * p[0] + m[7] * p[1] + m[8] * p[2])

    def world_to_local(self, p):
        m, o = self.node.getOrientation(), self.position()
        d = (p[0] - o[0], p[1] - o[1], p[2] - o[2])
        return (m[0] * d[0] + m[3] * d[1] + m[6] * d[2],
                m[1] * d[0] + m[4] * d[1] + m[7] * d[2],
                m[2] * d[0] + m[5] * d[1] + m[8] * d[2])

    def step(self):
        return self.robot.step(self.dt) != -1

    # ---------- low-level wheel commands ----------
    def stop(self):
        for w in self.wheels:
            w.setVelocity(0.0)

    def set_wheels(self, vx_body, vy_body, rot_cmd=0.0):
        """vx,vy in m/s (robot frame); rot_cmd in wheel rad/s."""
        a = vx_body / METRES_PER_SECOND_PER_RAD
        b = vy_body / METRES_PER_SECOND_PER_RAD
        s = self.rot_sign if self.rot_sign else 1
        pat = (1, -1, 1, -1)
        sp = [a + b + s * rot_cmd * pat[0], a - b + s * rot_cmd * pat[1],
              a - b + s * rot_cmd * pat[2], a + b + s * rot_cmd * pat[3]]
        peak = max(abs(v) for v in sp)
        if peak > self.max_wheel:
            sp = [v * self.max_wheel / peak for v in sp]
        if self.wheel_filter:                  # slip acts AFTER the motor command
            sp = self.wheel_filter(sp)
        for w, v in zip(self.wheels, sp):
            w.setVelocity(v)

    # ---------- rotation ----------
    def calibrate_rotation(self):
        """Find which wheel pattern turns the robot counter-clockwise."""
        self.step()
        h0 = self.heading()
        self.rot_sign = 1
        for _ in range(20):
            self.set_wheels(0, 0, 0.6)
            self.step()
        self.stop()
        for _ in range(10):
            self.step()
        d = normalize_angle(self.heading() - h0)
        if abs(d) < math.radians(0.3):
            print("WARNING: rotation calibration saw no motion; heading hold disabled")
            self.rot_sign = None
            return False
        self.rot_sign = 1 if d > 0 else -1
        print(f"Rotation sign detected: {self.rot_sign}")
        return True

    def rotate_to(self, desired, tol=ROTATION_TOLERANCE, speed_max=MAX_ROTATION_SPEED):
        if self.rot_sign is None:
            return False
        for it in range(ROTATION_TIMEOUT):
            err = normalize_angle(desired - self.heading())
            if abs(err) < tol:
                self.stop()
                for _ in range(8):
                    self.step()
                if abs(normalize_angle(desired - self.heading())) < tol * 2:
                    print(f"  rotation done: heading {math.degrees(self.heading()):.1f} deg "
                          f"(target {math.degrees(desired):.1f})")
                    return True
            speed = clamp(abs(ROTATION_KP * err), MIN_ROTATION_SPEED, speed_max)
            self.set_wheels(0, 0, math.copysign(speed, err))
            if not self.step():
                return False
        self.stop()
        print("  WARNING: rotation timed out")
        return False

    # ---------- PID translation ----------
    def drive_to(self, tx, ty, tol, hold_heading=None):
        """PID position control towards (tx,ty) in WORLD coordinates."""
        ix = iy = 0.0
        pex = pey = 0.0
        dt = self.dt / 1000.0
        hold = hold_heading if hold_heading is not None else self.heading()
        for _ in range(WAYPOINT_ITER_LIMIT):
            x, y, _z = self.position()
            ex, ey = tx - x, ty - y
            if math.hypot(ex, ey) < tol:
                return True
            ix = clamp(ix + ex * dt, -INTEGRAL_LIMIT, INTEGRAL_LIMIT)
            iy = clamp(iy + ey * dt, -INTEGRAL_LIMIT, INTEGRAL_LIMIT)
            vx = KP * ex + KI * ix + KD * (ex - pex) / dt
            vy = KP * ey + KI * iy + KD * (ey - pey) / dt
            pex, pey = ex, ey
            sp = math.hypot(vx, vy)
            if sp > MAX_LINEAR_SPEED:
                vx, vy = vx * MAX_LINEAR_SPEED / sp, vy * MAX_LINEAR_SPEED / sp
            h = self.heading()
            c, s = math.cos(h), math.sin(h)
            vbx, vby = c * vx + s * vy, -s * vx + c * vy      # world -> body
            rot = 0.0
            if HEADING_HOLD and self.rot_sign:
                rot = clamp(HEADING_HOLD_KP * normalize_angle(hold - h),
                            -HEADING_HOLD_MAX, HEADING_HOLD_MAX)
            self.set_wheels(vbx, vby, rot)
            if not self.step():
                return False
        return False

    def follow(self, waypoints):
        hold = self.heading()
        for i, (wx, wy) in enumerate(waypoints):
            last = i == len(waypoints) - 1
            tol = FINAL_POSITION_TOLERANCE if last else WAYPOINT_TOLERANCE
            if not self.drive_to(wx, wy, tol, hold):
                self.stop()
                print(f"  WARNING: waypoint {i} not reached")
                return False
        self.stop()
        for _ in range(10):
            self.step()
        return True

    def move_body(self, forward, left=0.0):
        """Straight move relative to the robot's current heading."""
        x, y, _ = self.position()
        h = self.heading()
        tx = x + forward * math.cos(h) - left * math.sin(h)
        ty = y + forward * math.sin(h) + left * math.cos(h)
        ok = self.drive_to(tx, ty, 0.015, h)
        self.stop()
        for _ in range(10):
            self.step()
        return ok


class GridPlanner:
    """Occupancy grid + A* (8-connected, no diagonal corner cutting)."""

    def __init__(self, waste_nodes, xy_fn=None):
        self.waste_nodes = waste_nodes          # name -> Node
        self.xy_fn = xy_fn                      # name -> (x, y) as SEEN by the cameras (None = unknown)

    def w2g(self, x, y):
        c = int((x - WORLD_MIN) / CELL_SIZE)
        r = int((y - WORLD_MIN) / CELL_SIZE)
        return clamp(r, 0, GRID_SIZE - 1), clamp(c, 0, GRID_SIZE - 1)

    def g2w(self, r, c):
        return (WORLD_MIN + (c + 0.5) * CELL_SIZE, WORLD_MIN + (r + 0.5) * CELL_SIZE)

    def build_grid(self, robot_radius, ignore=(), extra=()):
        """True = blocked.  Waste in `ignore` (e.g. the one we hold) is skipped."""
        circles = []
        for name, node in self.waste_nodes.items():
            if name in ignore:
                continue
            if self.xy_fn is not None:          # map built from what the robot has SEEN
                xy = self.xy_fn(name)
                if xy is None:
                    continue                    # not seen (or already delivered): not an obstacle
                p = (xy[0], xy[1], 99.0)
            else:
                p = node.getField("translation").getSFVec3f()
            if p[2] > BIN_FLOOR_TOP + 0.02 and any(
                    abs(p[0] - bx) < BIN_HALF_INNER and abs(p[1] - by) < BIN_HALF_INNER
                    for bx, by in BINS.values()):
                continue                        # already inside a bin
            circles.append((p[0], p[1], WASTE_RADII[name] + robot_radius + SAFETY_MARGIN))
        bin_half = BIN_HALF_OUTER + robot_radius + SAFETY_MARGIN
        edge = robot_radius + SAFETY_MARGIN
        grid = [[False] * GRID_SIZE for _ in range(GRID_SIZE)]
        for r in range(GRID_SIZE):
            for c in range(GRID_SIZE):
                x, y = self.g2w(r, c)
                if (x < WORLD_MIN + edge or x > WORLD_MAX - edge or
                        y < WORLD_MIN + edge or y > WORLD_MAX - edge):
                    grid[r][c] = True
                    continue
                if any(abs(x - bx) <= bin_half and abs(y - by) <= bin_half
                       for bx, by in BINS.values()):
                    grid[r][c] = True
                    continue
                if any(abs(x - ox) <= oh + robot_radius + SAFETY_MARGIN and
                       abs(y - oy) <= oh + robot_radius + SAFETY_MARGIN
                       for ox, oy, oh in list(OBSTACLES) + list(extra)):
                    grid[r][c] = True
                    continue
                if any(math.hypot(x - cx, y - cy) <= cr for cx, cy, cr in circles):
                    grid[r][c] = True
        return grid

    def astar(self, grid, start, goal):
        if grid[goal[0]][goal[1]]:
            return None
        open_l = [(0.0, start)]
        came, g = {}, {start: 0.0}
        moves = [(-1, 0, 1), (1, 0, 1), (0, -1, 1), (0, 1, 1),
                 (-1, -1, 1.4142), (-1, 1, 1.4142), (1, -1, 1.4142), (1, 1, 1.4142)]
        while open_l:
            _, cur = heapq.heappop(open_l)
            if cur == goal:
                path = [cur]
                while cur in came:
                    cur = came[cur]
                    path.append(cur)
                return path[::-1]
            for dr, dc, cost in moves:
                nr, nc = cur[0] + dr, cur[1] + dc
                if not (0 <= nr < GRID_SIZE and 0 <= nc < GRID_SIZE) or grid[nr][nc]:
                    continue
                if dr and dc and (grid[cur[0] + dr][cur[1]] or grid[cur[0]][cur[1] + dc]):
                    continue                    # no corner cutting
                ng = g[cur] + cost
                if (nr, nc) not in g or ng < g[(nr, nc)]:
                    g[(nr, nc)] = ng
                    came[(nr, nc)] = cur
                    h = math.hypot(goal[0] - nr, goal[1] - nc)
                    heapq.heappush(open_l, (ng + h, (nr, nc)))
        return None

    def plan(self, start_xy, goal_xy, robot_radius, ignore=(), extra=(), free_radius=0.0):
        """World-coordinate path (list of (x,y)) or None.  The start cell is
        always allowed so the robot can leave a tight spot."""
        grid = self.build_grid(robot_radius, ignore, extra)
        s = self.w2g(*start_xy)
        grid[s[0]][s[1]] = False
        if free_radius > 0:            # the robot is physically there already: let it escape tight spots
            for r in range(GRID_SIZE):
                for c in range(GRID_SIZE):
                    x, y = self.g2w(r, c)
                    if math.hypot(x - start_xy[0], y - start_xy[1]) <= free_radius:
                        grid[r][c] = False
        path = self.astar(grid, s, self.w2g(*goal_xy))
        if path is None:
            return None
        return [self.g2w(r, c) for r, c in path][1:] or [goal_xy]

    def plan_best_of(self, start_xy, candidates, robot_radius, ignore=(), extra=()):
        """Run A* to many candidate goals, return (goal, path) with the
        shortest path (this is how the approach pose around an object is
        chosen)."""
        grid = self.build_grid(robot_radius, ignore, extra)
        s = self.w2g(*start_xy)
        grid[s[0]][s[1]] = False
        best = None
        for cx, cy in candidates:
            g = self.w2g(cx, cy)
            path = self.astar(grid, s, g)
            if path is None:
                continue
            length = sum(math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1])
                         for i in range(len(path) - 1))
            if best is None or length < best[0]:
                best = (length, (cx, cy), [self.g2w(r, c) for r, c in path][1:])
        return None if best is None else (best[1], best[2])
