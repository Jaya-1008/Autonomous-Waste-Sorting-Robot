"""
experiments.py  -  the three required test cases.

  CASE 1  IDEAL               clear arena, no slip, no noise, no feedback.  Baseline.
  CASE 2  NON_IDEAL_NO_PID    wheel slip + sensor noise + UNEXPECTED OBSTACLES on / near the
                              planned route.  The robot just follows its first plan.
  CASE 3  NON_IDEAL_WITH_PID  exactly the same slip, noise and obstacles, but the robot has
                              control: PID feedback + camera obstacle detection + A* re-planning.

Fair comparison (cases 2 and 3): identical start, identical first A* plan, identical time step,
identical disturbance sequence (same random seed) and IDENTICAL obstacle positions (they are
derived from the first plan, which is the same in both).  The only difference is control.

Planned position at time t = where a perfect robot following the CURRENT plan at the reference
speed profile would be.  After a re-plan the "planned" trajectory is the new plan.
"""
import bisect
import json
import math
import os
import time
import config as cfg
from config import *
from navigation import GridPlanner, normalize_angle, clamp
from disturbance_models import WheelSlipModel, SensorNoise
from data_logger import RunLogger, MODE_FILES, carry_files, rebuild_summary

MODES = ("IDEAL", "NON_IDEAL_NO_PID", "NON_IDEAL_WITH_PID")
VIDEO_NAMES = {"IDEAL": "video1_ideal_movement.mp4",
               "NON_IDEAL_NO_PID": "video2_nonideal_without_pid.mp4",
               "NON_IDEAL_WITH_PID": "video3_nonideal_with_pid.mp4"}
CARRY_VIDEO_NAMES = {"IDEAL": "carry_video1_ideal.mp4",
                     "NON_IDEAL_NO_PID": "carry_video2_nonideal_without_pid.mp4",
                     "NON_IDEAL_WITH_PID": "carry_video3_nonideal_with_pid.mp4"}
TRAIL_COLOUR = {"IDEAL": "0 0.7 1", "NON_IDEAL_NO_PID": "1 0.1 0.1", "NON_IDEAL_WITH_PID": "1 1 0"}
INITIAL_WASTE = {"PLASTIC_BOTTLE": (-2.0, 0.0), "CRUMPLED_PAPER": (-1.0, 0.0), "ALUMINIUM_CAN": (0.0, 1.0)}


# ------------------------------------------------------------------ reference
class ReferenceTrajectory:
    """A* polyline traversed with a trapezoidal speed profile."""

    def __init__(self, pts, v, a):
        self.pts, self.v, self.a = pts, v, a
        self.cum = [0.0]
        for i in range(1, len(pts)):
            self.cum.append(self.cum[-1] + math.dist(pts[i], pts[i - 1]))
        self.L = self.cum[-1]
        self.ta = v / a
        self.sa = 0.5 * a * self.ta ** 2
        if self.L < 2 * self.sa:
            raise ValueError("path too short for this speed profile")
        self.tc = (self.L - 2 * self.sa) / v
        self.T = 2 * self.ta + self.tc

    def _s_v(self, t):
        if t <= 0:
            return 0.0, 0.0
        if t < self.ta:
            return 0.5 * self.a * t * t, self.a * t
        if t < self.ta + self.tc:
            return self.sa + self.v * (t - self.ta), self.v
        if t < self.T:
            tau = self.T - t
            return self.L - 0.5 * self.a * tau * tau, self.a * tau
        return self.L, 0.0

    def point_at(self, s):
        i = min(max(bisect.bisect_right(self.cum, s) - 1, 0), len(self.pts) - 2)
        seg = self.cum[i + 1] - self.cum[i]
        f = 0.0 if seg < 1e-9 else min(max((s - self.cum[i]) / seg, 0.0), 1.0)
        (x0, y0), (x1, y1) = self.pts[i], self.pts[i + 1]
        ux, uy = ((x1 - x0) / seg, (y1 - y0) / seg) if seg > 1e-9 else (0.0, 0.0)
        return x0 + f * (x1 - x0), y0 + f * (y1 - y0), ux, uy

    def state(self, t):
        s, sp = self._s_v(t)
        x, y, ux, uy = self.point_at(s)
        return x, y, sp * ux, sp * uy

    def remaining_samples(self, t, step=0.05):
        """Points of the path still ahead of the reference at time t."""
        s = self._s_v(t)[0]
        out = []
        while s <= self.L:
            x, y, _, _ = self.point_at(s)
            out.append((x, y))
            s += step
        return out


def simplify(pts):
    """Drop points lying on a straight line (same A* path, fewer vertices)."""
    out = [pts[0]]
    for i in range(1, len(pts) - 1):
        d1 = (round(pts[i][0] - out[-1][0], 6), round(pts[i][1] - out[-1][1], 6))
        d2 = (round(pts[i + 1][0] - pts[i][0], 6), round(pts[i + 1][1] - pts[i][1], 6))
        cross = d1[0] * d2[1] - d1[1] * d2[0]
        dot = d1[0] * d2[0] + d1[1] * d2[1]
        if abs(cross) > 1e-6 or dot < 0:
            out.append(pts[i])
    out.append(pts[-1])
    return out


def polyline_length(pts):
    return sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))


# ------------------------------------------------------------------ helpers
class PID:
    def __init__(self, kp, ki, kd, i_lim=0.5):
        self.kp, self.ki, self.kd, self.i_lim = kp, ki, kd, i_lim
        self.i = 0.0
        self.prev = None
        self.d = 0.0

    def step(self, e, dt):
        self.i = clamp(self.i + e * dt, -self.i_lim, self.i_lim)
        raw = 0.0 if self.prev is None else (e - self.prev) / dt
        self.d = 0.2 * raw + 0.8 * self.d          # low-pass: measurement is noisy
        self.prev = e
        return self.kp * e + self.ki * self.i + self.kd * self.d


def box_distance(x, y, ox, oy, oh):
    """Distance from a point to the edge of an axis-aligned square (0 if inside)."""
    return math.hypot(max(abs(x - ox) - oh, 0.0), max(abs(y - oy) - oh, 0.0))


class CollisionMonitor:
    """Counts collision EVENTS using the TRUE pose (robot ~ circle of 0.30 m)."""
    R = 0.30

    def __init__(self, waste_nodes, ignore=(), obstacles=()):
        self.circles = []
        for n, nd in waste_nodes.items():
            if n in ignore:                      # e.g. the object we are carrying
                continue
            p = nd.getField("translation").getSFVec3f()
            self.circles.append((p[0], p[1], WASTE_RADII[n]))
        self.obstacles = list(OBSTACLES) + list(obstacles)
        self.count, self.inside = 0, False

    def update(self, x, y):
        hit = any(math.hypot(x - cx, y - cy) < self.R + r for cx, cy, r in self.circles)
        hit = hit or any(abs(x - bx) < BIN_HALF_OUTER + self.R and abs(y - by) < BIN_HALF_OUTER + self.R
                         for bx, by in BINS.values())
        hit = hit or any(box_distance(x, y, ox, oy, oh) < self.R for ox, oy, oh in self.obstacles)
        hit = hit or abs(x) > 5.0 - self.R or abs(y) > 5.0 - self.R
        if hit and not self.inside:
            self.count += 1
        self.inside = hit
        return self.count

    def clearance(self, x, y):
        if not self.obstacles:
            return 99.0
        return min(box_distance(x, y, ox, oy, oh) for ox, oy, oh in self.obstacles)


def path_blocked(samples, obstacles, radius):
    m = radius + SAFETY_MARGIN
    return any(abs(x - ox) <= oh + m and abs(y - oy) <= oh + m
               for (x, y) in samples for ox, oy, oh in obstacles)


# ------------------------------------------------------------------ visual objects
def _spawn(children, x, y, rgb, r=0.03):
    try:
        children.importMFNodeFromString(
            -1, f"Solid {{ translation {x:.3f} {y:.3f} 0.006 children [ Shape {{ appearance PBRAppearance "
                f"{{ baseColor {rgb} emissiveColor {rgb} roughness 1 metalness 0 }} "
                f"geometry Cylinder {{ height 0.004 radius {r} }} }} ] }}")
        return True
    except Exception:
        return False


def spawn_obstacle(children, x, y, half, idx):
    s = 2 * half
    try:
        children.importMFNodeFromString(-1, f"""Solid {{
  translation {x:.3f} {y:.3f} 0.2
  children [ Shape {{ appearance PBRAppearance {{ baseColor 0.95 0.55 0.1 roughness 0.8 metalness 0 }}
                      geometry Box {{ size {s} {s} 0.4 }} }} ]
  name "unexpected obstacle {idx}"
  model "obstacle"
  recognitionColors [ 1 0.5 0 ]
  boundingObject Box {{ size {s} {s} 0.4 }}
}}""")
        return children.getMFNode(-1)
    except Exception as e:
        print(f"  (could not create obstacle: {e})")
        return None


def make_scenario(ref, waste, ignore=()):
    """
    Unexpected obstacles for the NON-IDEAL cases, derived from the first plan:
      #1 exactly ON the planned path (45 % of the way),
      #2 NEAR the path, 0.65 m beside it (70 % of the way).
    Deterministic, so cases 2 and 3 get identical obstacles.
    """
    half = OBSTACLE_SIZE / 2
    others = [nd.getField("translation").getSFVec3f() for n, nd in waste.items() if n not in ignore]
    start, end = ref.pts[0], ref.pts[-1]
    out = []
    for frac, off in ((0.45, 0.0), (0.70, 0.65)):
        x, y, ux, uy = ref.point_at(frac * ref.L)
        nx, ny = -uy, ux
        for sign in ((1,) if off == 0 else (1, -1)):
            cx, cy = x + sign * off * nx, y + sign * off * ny
            ok = abs(cx) < 4.2 and abs(cy) < 4.2
            ok = ok and math.hypot(cx - start[0], cy - start[1]) > 1.0 and math.hypot(cx - end[0], cy - end[1]) > 1.2
            ok = ok and all(math.hypot(cx - o[0], cy - o[1]) > 0.8 for o in others)
            ok = ok and not any(abs(cx - bx) < BIN_HALF_OUTER + half + 0.7 and abs(cy - by) < BIN_HALF_OUTER + half + 0.7
                                for bx, by in BINS.values())
            ok = ok and all(math.hypot(cx - o[0], cy - o[1]) > 1.2 for o in out)
            if ok:
                out.append((cx, cy, half))
                break
    return out


# ------------------------------------------------------------------ video
def start_video(robot, filename):
    path = os.path.join(cfg.VIDEOS_DIR, filename)
    if not RECORD_VIDEO:
        return None
    try:
        os.makedirs(cfg.VIDEOS_DIR, exist_ok=True)
        robot.movieStartRecording(path, VIDEO_WIDTH, VIDEO_HEIGHT, 0, VIDEO_QUALITY, VIDEO_SPEEDUP, False)
        print(f"recording video -> {path}")
        return path
    except Exception as e:
        print(f"(video recording not started: {e}; use Tools > Make Movie instead)")
        return None


def stop_video(robot, dt_ms, path):
    """Stop recording and WAIT until Webots has finished encoding the file."""
    if not path:
        return
    robot.movieStopRecording()
    print("finishing video encoding - please wait, do NOT reload the world yet ...")
    t_end = time.time() + 240
    while not robot.movieIsReady() and time.time() < t_end:
        if robot.step(dt_ms) == -1:
            break
    # Webots keeps writing the file for a while after movieIsReady() - wait some extra wall-clock time
    t_end = time.time() + VIDEO_EXTRA_WAIT_S
    while time.time() < t_end:
        if robot.step(dt_ms) == -1:
            break
    if robot.movieFailed():
        print("WARNING: Webots reports that the video failed - use Tools > Make Movie, or run this test again")
    else:
        print(f"video file: {path}")
    print("IMPORTANT: wait until the console shows 'INFO: Video creation finished' (or the file size in the "
          "videos folder stops growing) BEFORE you reload the world.")


# ------------------------------------------------------------------ the run
def track_path(robot, node, base, waste, mode, dt_ms, pts, planned_heading, ignore=(),
               perception=None, replan_fn=None, optimal_fn=None, radius=ROBOT_RADIUS, scenario_pts=None):
    """
    Execute the A* polyline `pts` from the robot's CURRENT pose in the chosen mode and log it.
    Returns (RunLogger, info dict).
    """
    dt = dt_ms / 1000.0
    ref = ReferenceTrajectory(pts, EXP_V_REF, EXP_ACCEL)
    first_len = ref.L
    print(f"reference: length {ref.L:.2f} m, duration {ref.T:.1f} s, planned heading "
          f"{math.degrees(planned_heading):.1f} deg")
    root = robot.getRoot().getField("children")
    # --- unexpected obstacles (non-ideal cases only; identical in cases 2 and 3)
    scenario, obs_nodes = [], []
    if mode != "IDEAL":
        sref = ref
        if scenario_pts:                                 # fixed nominal route -> identical obstacles in cases 2 and 3
            try:
                sref = ReferenceTrajectory(scenario_pts, EXP_V_REF, EXP_ACCEL)
            except ValueError:
                sref = ref
        scenario = make_scenario(sref, waste, ignore)
        for k, (ox, oy, oh) in enumerate(scenario, 1):
            obs_nodes.append(spawn_obstacle(root, ox, oy, oh, k))
            if perception is not None:
                perception.sim_add(ox, oy, oh)           # only used by the simulated camera sensor
        print(f"UNEXPECTED OBSTACLES placed on/near the planned route: "
              f"{[(round(a, 2), round(b, 2)) for a, b, _ in scenario]}")
    opt_len = optimal_fn(scenario) if (optimal_fn and scenario) else first_len
    print(f"optimal path length (obstacles known from the start): {opt_len:.2f} m")

    # --- cameras: if the robot does not have a camera all around, it first turns on the spot to look
    use_sensing = (mode == "NON_IDEAL_WITH_PID" and perception is not None and perception.ok and replan_fn is not None)
    pre_known = []
    if use_sensing and perception.needs_sweep:
        print("[PERCEPTION] the cameras do not cover the direction of travel: turning on the spot to look first ...")
        pre_known = perception.sweep()
        print(f"[PERCEPTION] look-around found {len(pre_known)} obstacle(s): "
              f"{[(round(x, 2), round(y, 2)) for x, y, _ in pre_known]}")

    slip = noise = None
    if mode != "IDEAL":
        slip = WheelSlipModel(EXPERIMENT_SEED, dt, SLIP_MEAN, SLIP_BIAS_SIGMA, SLIP_OU_SIGMA, SLIP_TAU, SLIP_MAX)
        noise = SensorNoise(EXPERIMENT_SEED, NOISE_POS_SIGMA, NOISE_HEADING_SIGMA)
        print(f"per-wheel slip bias: {[round(b, 4) for b in slip.bias]}")
    base.max_wheel = EXP_MAX_WHEEL_SPEED
    base.wheel_filter = slip.apply if slip else None
    pid_x, pid_y = PID(KP, KI, KD), PID(KP, KI, KD)
    pid_h = PID(HEAD_KP, HEAD_KI, HEAD_KD)

    if DRAW_MARKERS:
        s = 0.0
        while s <= ref.L:
            x, y, _, _ = ref.point_at(s)
            _spawn(root, x, y, "0 1 0", 0.025)
            s += 0.25

    log, col = RunLogger(), CollisionMonitor(waste, ignore, scenario)
    if mode == "NON_IDEAL_WITH_PID" and not use_sensing:
        print("WARNING: no camera/replanning available - running PID only")
    known, replans, replan_ms, last_replan_t = list(pre_known), 0, 0.0, -99.0
    known_rng = [9.0] * len(known)                       # range at which each obstacle was last measured
    every = perception.sense_every if perception is not None else 2
    blk_r = min(radius, 0.45)                            # clearance used by the "path blocked" test
    ref_t, t0, step_i = 0.0, robot.getTime(), 0
    t_cap = ref.T * 3 + EXP_SETTLE_S + 40
    dist, last_xy, next_dot = 0.0, None, 0.0
    c, s_ = math.cos, math.sin

    def record(t, xa, ya, tha, xm, ym, thm, xr, yr):
        nonlocal dist, last_xy
        if last_xy is not None:
            dist += math.hypot(xa - last_xy[0], ya - last_xy[1])
        last_xy = (xa, ya)
        log.add(time_s=t, actual_x=xa, actual_y=ya, actual_heading_deg=math.degrees(tha),
                measured_x=xm, measured_y=ym, measured_heading_deg=math.degrees(thm),
                planned_x=xr, planned_y=yr, planned_heading_deg=math.degrees(planned_heading),
                position_error_m=math.hypot(xa - xr, ya - yr),
                heading_error_deg=math.degrees(normalize_angle(tha - planned_heading)),
                distance_travelled_m=dist, collisions=col.update(xa, ya), replans=replans,
                replan_time_ms=replan_ms, min_clearance_m=col.clearance(xa, ya),
                optimal_length_m=opt_len, navigation_status="RUNNING", sorting_result="")

    while True:
        t = robot.getTime() - t0
        if ref_t > ref.T + EXP_SETTLE_S or t > t_cap:
            break
        xa, ya, _ = base.position()
        tha = base.heading()
        if slip:
            slip.step()
        xm, ym, thm = noise.measure(xa, ya, tha) if noise else (xa, ya, tha)

        # ---------- sensing + re-planning (case 3 only)
        if use_sensing and step_i % every == 0:
            dets = perception.observe(pose=(xm, ym, thm))
            new = False
            for ox, oy, oh, orng, cut in perception.obstacle_dets(dets):
                near = [i for i, k in enumerate(known) if math.hypot(ox - k[0], oy - k[1]) < 0.6]
                if not near:
                    known.append((ox, oy, oh)); known_rng.append(orng)
                    new = True
                    print(f"  [t={t:5.1f}s] camera: obstacle detected at ({ox:.2f},{oy:.2f}), range {orng:.2f} m")
                else:
                    i = near[0]
                    if not cut and orng < known_rng[i] - 0.3:   # a closer, uncut look is more accurate
                        moved = math.hypot(ox - known[i][0], oy - known[i][1])
                        known[i], known_rng[i] = (ox, oy, oh), orng
                        if moved > 0.15:
                            new = True
                            print(f"  [t={t:5.1f}s] camera: obstacle position corrected to ({ox:.2f},{oy:.2f}) "
                                  f"from {orng:.2f} m ({moved * 100:.0f} cm)")
            blocked = bool(known) and path_blocked(ref.remaining_samples(ref_t), known, blk_r)
            if blocked and (new or t - last_replan_t > 3.0) and replans < 8:
                last_replan_t = t
                base.set_wheels(0, 0, 0)
                tp = time.perf_counter()
                new_pts = replan_fn(xm, ym, list(known))
                ms = (time.perf_counter() - tp) * 1000.0
                replan_ms += ms
                done = False
                if new_pts:
                    try:
                        ref = ReferenceTrajectory(new_pts, EXP_V_REF, EXP_ACCEL)
                        pts, ref_t, done = new_pts, 0.0, True
                    except ValueError:
                        done = False
                if done:
                    replans += 1
                    # the planner may have needed a smaller clearance to get through a gap: test the new
                    # path with the clearance it really has, otherwise it would be re-planned again and again
                    samples = ref.remaining_samples(0.0)
                    for r_try in (min(radius, 0.45), 0.42, 0.35, 0.30):
                        blk_r = r_try
                        if not path_blocked(samples, known, r_try):
                            break
                    pid_x, pid_y = PID(KP, KI, KD), PID(KP, KI, KD)
                    print(f"  RE-PLAN #{replans}: path blocked -> new A* path, length {ref.L:.2f} m "
                          f"({ms:.0f} ms planning)")
                    if DRAW_MARKERS:
                        s = 0.0
                        while s <= ref.L:
                            x, y, _, _ = ref.point_at(s)
                            _spawn(root, x, y, "1 0 1", 0.025)
                            s += 0.25
                else:
                    print("  RE-PLAN failed (no free path) - keeping the old plan")
                xr, yr, _, _ = ref.state(ref_t)
                for _ in range(8):                       # brief stop while "thinking"
                    base.set_wheels(0, 0, 0)
                    t = robot.getTime() - t0
                    xa, ya, _ = base.position()
                    tha = base.heading()
                    record(t, xa, ya, tha, xa, ya, tha, xr, yr)
                    robot.step(dt_ms)
                continue

        xr, yr, vxr, vyr = ref.state(ref_t)
        if mode == "NON_IDEAL_WITH_PID":
            ex, ey = xr - xm, yr - ym
            cx = clamp(pid_x.step(ex, dt), -PID_MAX_CORRECTION, PID_MAX_CORRECTION)
            cy = clamp(pid_y.step(ey, dt), -PID_MAX_CORRECTION, PID_MAX_CORRECTION)
            vwx, vwy = vxr + cx, vyr + cy
            rot = clamp(pid_h.step(normalize_angle(planned_heading - thm), dt), -1.0, 1.0)
            vbx = c(thm) * vwx + s_(thm) * vwy         # world -> body using MEASURED heading
            vby = -s_(thm) * vwx + c(thm) * vwy
        else:                                          # open loop: assumes heading == planned heading
            vbx = c(planned_heading) * vxr + s_(planned_heading) * vyr
            vby = -s_(planned_heading) * vxr + c(planned_heading) * vyr
            rot = 0.0
        base.set_wheels(vbx, vby, rot)
        record(t, xa, ya, tha, xm, ym, thm, xr, yr)
        if DRAW_MARKERS and t >= next_dot:
            _spawn(root, xa, ya, TRAIL_COLOUR[mode], 0.02)
            next_dot += 0.3
        ref_t += dt
        step_i += 1
        if robot.step(dt_ms) == -1:
            break

    base.stop()
    base.wheel_filter = None
    for _ in range(10):
        robot.step(dt_ms)
    gx, gy = ref.pts[-1]
    xa, ya, _ = base.position()
    final_err = math.hypot(xa - gx, ya - gy)
    log.rows[-1]["navigation_status"] = "COMPLETED" if final_err <= EXP_GOAL_TOL else "NOT_COMPLETED"
    info = dict(obstacles=scenario, replans=replans, replan_ms=replan_ms, obstacle_nodes=obs_nodes,
                first_length=first_len, optimal_length=opt_len)
    return log, info


def remove_obstacles(info, perception=None):
    if perception is not None:
        perception.sim_clear()
    for nd in info.get("obstacle_nodes", []):
        try:
            if nd is not None:
                nd.remove()
        except Exception:
            pass


def finish_run(log, key, files, out_name, sorting_result="", obstacles=None):
    """Save the CSV of this run; key = mode or (mode, object). Rebuild the summary."""
    mode, obj = key if isinstance(key, tuple) else (key, "")
    log.rows[-1]["sorting_result"] = sorting_result
    csv_path = os.path.join(cfg.RESULTS_DIR, files[key])
    log.save(csv_path)
    if obstacles:
        with open(csv_path.replace(".csv", ".obstacles.json"), "w") as f:
            json.dump(obstacles, f)
    summary_path, summaries = rebuild_summary(cfg.RESULTS_DIR, EXP_GOAL_TOL, files, out_name)
    me = [s for s in summaries if s["mode"] == mode and s["object"] == obj][0]
    print(f"\n--- RESULT ({mode} {obj}) ---")
    for k, v in me.items():
        print(f"  {k:26s} {v:.4f}" if isinstance(v, float) else f"  {k:26s} {v}")
    print(f"data  : {csv_path}\nsummary: {summary_path}")
    return me


def run_experiment(robot, node, base, waste, mode, dt_ms, perception=None):
    """Empty-route experiment (no payload): fixed start -> bin front."""
    if mode not in MODES:
        raise ValueError(f"TEST_MODE must be one of {MODES}, got {mode!r}")
    dt = dt_ms / 1000.0
    print(f"\n=========== EXPERIMENT: {mode} ===========")
    print(f"time step {dt_ms} ms | seed {EXPERIMENT_SEED} | v_ref {EXP_V_REF} m/s")
    for n, (ex, ey) in INITIAL_WASTE.items():
        p = waste[n].getField("translation").getSFVec3f()
        if math.hypot(p[0] - ex, p[1] - ey) > 0.05:
            print(f"WARNING: {n} is not at its start position - use File > Reload World before each run!")

    node.getField("translation").setSFVec3f([EXP_START[0], EXP_START[1], base.position()[2]])
    node.getField("rotation").setSFRotation([0, 0, 1, EXP_START_HEADING])
    node.resetPhysics()
    for _ in range(int(1.0 / dt)):
        robot.step(dt_ms)
    planner = GridPlanner(waste, xy_fn=(perception.object_xy if (perception is not None and perception.ok) else None))
    if perception is not None and perception.ok:
        perception.scan()                                   # look first, then plan
    cells = planner.plan(EXP_START, EXP_GOAL, ROBOT_RADIUS)
    if cells is None:
        print("ERROR: A* found no path"); return None
    pts = simplify([EXP_START] + cells)
    print(f"A* path: {len(cells)} cells -> {len(pts)} vertices")

    def replan_fn(x, y, obs):
        cl = planner.plan((x, y), EXP_GOAL, ROBOT_RADIUS, extra=obs, free_radius=0.45)
        return None if cl is None else simplify([(x, y)] + cl)

    def optimal_fn(obs):
        cl = planner.plan(EXP_START, EXP_GOAL, ROBOT_RADIUS, extra=obs)
        return polyline_length(simplify([EXP_START] + cl)) if cl else polyline_length(pts)

    video = start_video(robot, VIDEO_NAMES[mode])
    log, info = track_path(robot, node, base, waste, mode, dt_ms, pts, EXP_START_HEADING,
                           perception=perception, replan_fn=replan_fn, optimal_fn=optimal_fn)
    stop_video(robot, dt_ms, video)
    me = finish_run(log, mode, MODE_FILES, "performance_summary.csv", obstacles=info["obstacles"])
    print("Now: File > Reload World, change TEST_MODE in config.py, and run the next test.")
    return me
