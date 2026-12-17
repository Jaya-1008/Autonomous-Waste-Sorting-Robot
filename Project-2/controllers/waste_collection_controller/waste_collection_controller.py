"""
waste_collection_controller.py   (Webots R2025a, KUKA YouBot, Supervisor)

RUN_MODE in config.py selects what runs:
  "DEMO"             FINAL INTEGRATED DEMO: the robot LOOKS with its cameras (image processing in
                     vision.py), classifies the waste, plans its own route and order (A*), picks each
                     item (IK), carries it to the correct bin and releases it.  Records final_demo.mp4.
  "CARRY_EXPERIMENT" the three test cases (IDEAL / NON_IDEAL_NO_PID / NON_IDEAL_WITH_PID,
                     chosen by TEST_MODE) on the real task, for every object.
  "EXPERIMENT"       the same three cases on an empty route (no payload).
Modules (same folder): config navigation arm_kinematics manipulation perception vision
                       experiments disturbance_models data_logger
"""
import math
import time
from controller import Supervisor

from config import *
from navigation import Base, GridPlanner, normalize_angle
from manipulation import Arm


def log(msg):
    print(msg, flush=True)


class Ctx:
    """Everything the mission needs, in one place."""
    def __init__(self, robot, node, base, arm, planner, waste, perception, dt):
        self.robot, self.node, self.base, self.arm = robot, node, base, arm
        self.planner, self.waste, self.perception, self.dt = planner, waste, perception, dt


# ------------------------------------------------------------------ where is the object?
def truth_xy(ctx, name):
    t = ctx.waste[name].getField("translation").getSFVec3f()
    return (t[0], t[1])


STATS = {"camera": 0, "fallback": 0, "grasp_camera": 0, "grasp_fallback": 0}


def object_xy(ctx, name, tol=None, grasp=False):
    """Camera estimate if available and sane, otherwise the Supervisor position (logged).
    tol: accepted disagreement with the Supervisor localisation (default 2 cm + 2 cm per metre)."""
    p = ctx.perception
    if p is not None and p.ok:
        e = p.object_xy(name)
        if e is not None:
            t = truth_xy(ctx, name)
            err = math.hypot(e[0] - t[0], e[1] - t[1])
            rng = p.estimates[name]["range"]
            if tol is None:
                tol = max(0.02 + 0.02 * rng, 0.02)           # far objects may be less accurate
            if err <= tol or PERCEPTION_STRICT:
                STATS["grasp_camera" if grasp else "camera"] += 1
                return e
            log(f"  [PERCEPTION] {name}: camera estimate is {err * 100:.1f} cm off at {rng:.2f} m "
                f"(allowed {tol * 100:.1f} cm) -> using Supervisor position")
    STATS["grasp_fallback" if grasp else "fallback"] += 1
    return truth_xy(ctx, name)


def print_perception_stats(ctx):
    p = ctx.perception
    if p is None:
        return
    log("\n===== PERCEPTION REPORT =====")
    log(f"  source: {'REAL camera images (vision.py)' if p.real else 'SIMULATED camera sensor model'}")
    log(f"  navigation targets from camera: {STATS['camera']}, Supervisor fallback: {STATS['fallback']}")
    log(f"  GRASP targets from camera: {STATS['grasp_camera']}, Supervisor fallback: {STATS['grasp_fallback']} "
        f"(camera accepted if within {PICK_CAMERA_TOL * 1000:.0f} mm)")
    if p.camera_errors:
        errs = [e for _, e, _ in p.camera_errors]
        log(f"  close-range camera error: mean {sum(errs) / len(errs) * 1000:.1f} mm, "
            f"max {max(errs) * 1000:.1f} mm over {len(errs)} looks")


def pick_target_fn(ctx, name, spec):
    """Called by the arm right before grasping: look again (close range), return the target."""
    def fn():
        if ctx.perception is None or not ctx.perception.ok:
            return None
        ctx.perception.refine(name)                      # close-range look, full image resolution
        ctx.perception.check_against_truth(name)
        xy = object_xy(ctx, name, tol=PICK_CAMERA_TOL, grasp=True)
        return (xy[0], xy[1], spec["half_height"])           # objects stand on the floor
    return fn


# ------------------------------------------------------------------ navigation helpers
def go_to_pickup(ctx, name, ref=None):
    """Drive to a pick pose around the object.  ref=None: the pose with the shortest A* path from
    here.  ref=(x, y): the pose closest (by A*) to ref - used in the carry experiments with the bin,
    so the pick pose (and so the first transport plan) does not depend on how the last leg ended."""
    base, planner, spec = ctx.base, ctx.planner, OBJECTS[name]
    o = object_xy(ctx, name)
    R = ARM_BASE_X + spec["r_des"]            # robot centre -> object centre
    cands = [(o[0] + R * math.cos(math.radians(a)), o[1] + R * math.sin(math.radians(a)))
             for a in range(0, 360, 10)]
    x, y, _ = base.position()
    res = planner.plan_best_of((x, y) if ref is None else ref, cands, ROBOT_RADIUS)
    if res is not None and ref is not None:
        path = planner.plan((x, y), res[0], ROBOT_RADIUS)
        res = None if path is None else (res[0], path)
    if res is None:
        log("  ERROR: no collision-free approach position found")
        return False
    goal, path = res
    log(f"  approach pose ({goal[0]:.2f},{goal[1]:.2f}); A* path has {len(path)} cells")
    if not base.follow(path):
        return False
    # face the object, then fix the stand-off distance precisely
    for _ in range(2):
        if ctx.perception is not None and ctx.perception.ok:
            ctx.perception.observe()                      # look again from close by
        o = object_xy(ctx, name)
        x, y, _ = base.position()
        base.rotate_to(math.atan2(o[1] - y, o[0] - x))
        x, y, _ = base.position()
        dist = math.hypot(o[0] - x, o[1] - y)
        if abs(dist - R) > 0.01:
            base.move_body(dist - R)
    x, y, _ = base.position()
    dist = math.hypot(o[0] - x, o[1] - y)
    err = math.degrees(normalize_angle(math.atan2(o[1] - y, o[0] - x) - base.heading()))
    log(f"  at pick pose: distance to object {dist:.3f} m (want {R:.3f}), bearing error {err:.1f} deg")
    return True


def go_to_bin(ctx, name, bin_name):
    base, planner = ctx.base, ctx.planner
    bx, by = BINS[bin_name]
    pre = (bx, by + PRE_DOCK_DISTANCE)
    x, y, _ = base.position()
    path = None
    for rad in (CARRY_RADIUS, 0.50, 0.42):            # shrink clearance if the arena is cluttered
        path = planner.plan((x, y), pre, rad, ignore=(name,))
        if path is not None:
            if rad != CARRY_RADIUS:
                log(f"  (used reduced clearance {rad} m)")
            break
    if path is None:
        log("  ERROR: no path to the bin")
        return False
    log(f"  path to {bin_name}: {len(path)} cells")
    if not base.follow(path):
        return False
    base.rotate_to(-math.pi / 2)                      # face the bin (-Y)
    x, y, _ = base.position()                         # dock using the MEASURED pose
    forward = (y - by) - DOCK_DISTANCE
    left = bx - x                                      # facing -Y, "left" is +X
    base.move_body(forward, left)
    x, y, _ = base.position()
    log(f"  docked: {y - by:.3f} m from bin centre (want {DOCK_DISTANCE}), "
        f"lateral offset {x - bx:+.3f} m, heading {math.degrees(base.heading()):.1f} deg")
    return True


def pick_with_retries(ctx, name, spec, ref=None):
    for attempt in range(1, 4):          # re-navigate if the object was knocked away
        log(f"[1] navigate to pick pose (try {attempt})")
        if not go_to_pickup(ctx, name, ref):
            return dict(held=False, reason="navigation")
        log("[2] IK pickup")
        r = ctx.arm.pick(spec, ctx.waste[name], pick_target_fn(ctx, name, spec))
        if r["held"]:
            return r
        ctx.arm.go_home()
    return r


# ------------------------------------------------------------------ DEMO (smart)
def process(ctx, name):
    base, arm, node = ctx.base, ctx.arm, ctx.waste[name]
    spec = OBJECTS[name]
    t0 = time.time()
    log(f"\n===== {name} -> {spec['bin']} (bin chosen from the camera classification) =====")
    r = pick_with_retries(ctx, name, spec)
    if not r["held"]:
        arm.go_home()
        return dict(name=name, picked=False, placed=False, why=r["reason"])
    log("[3] carry pose")
    arm.to_carry_pose(spec)
    log("[4] transport to bin")
    if not go_to_bin(ctx, name, spec["bin"]):
        return dict(name=name, picked=True, placed=False, why="bin navigation")
    o = node.getField("translation").getSFVec3f()
    held_dist = math.dist((o[0], o[1], o[2] + spec["dz"]), arm.g_world(arm.depth_for(spec)))
    log(f"  object still in gripper after transport: {held_dist * 100:.1f} cm from gripper point")
    if held_dist > 0.08:
        log("  OBJECT LOST IN TRANSIT - aborting release, will retry from its new position")
        arm.open_gripper(spec["diameter"])
        arm.go_home()
        base.move_body(-0.40)
        return dict(name=name, picked=False, placed=False, why="lost in transit")
    log("[5] release over bin")
    p = arm.place(spec, node, spec["bin"])
    if p["released"] and ctx.perception is not None:
        ctx.perception.forget(name)
    log("[6] back away from bin")
    base.move_body(-0.40)
    return dict(name=name, picked=True, placed=p["released"], why=p["reason"],
                seconds=round(time.time() - t0, 1))


def look_and_plan_order(ctx, names):
    """Scan with the cameras, then choose the visiting order by A* path length (nearest first)."""
    p = ctx.perception
    if p is None or not p.ok:
        return list(names)
    found = p.scan()
    log("\n[PERCEPTION] cameras see:")
    for n in names:
        if n in found:
            t = truth_xy(ctx, n)
            log(f"   {n:16s} at ({found[n][0]:+.2f},{found[n][1]:+.2f})  -> bin {OBJECTS[n]['bin']}   "
                f"(error vs truth {math.hypot(found[n][0] - t[0], found[n][1] - t[1]) * 100:.1f} cm)")
        else:
            log(f"   {n:16s} NOT seen by any camera")
    seen = [n for n in names if n in found]
    order, pos = [], ctx.base.position()[:2]
    remaining = list(seen)
    while remaining:
        best = None
        for n in remaining:
            o = object_xy(ctx, n)
            R = ARM_BASE_X + OBJECTS[n]["r_des"]
            cands = [(o[0] + R * math.cos(math.radians(a)), o[1] + R * math.sin(math.radians(a)))
                     for a in range(0, 360, 30)]
            res = ctx.planner.plan_best_of(pos, cands, ROBOT_RADIUS)
            cost = len(res[1]) if res else 10 ** 6
            if best is None or cost < best[0]:
                best = (cost, n, o)
        order.append(best[1])
        remaining.remove(best[1])
        pos = best[2]                                   # rough: next planning starts near that object
    order += [n for n in names if n not in seen]        # unseen ones last (fallback to truth)
    log(f"[PLAN] visiting order chosen by the robot: {order}")
    return order


# ------------------------------------------------------------------ CARRY EXPERIMENT
def carry_leg(ctx, name, mode, ex, files):
    """Pick `name`, carry it to its bin in the chosen test mode, release, log."""
    base, arm, planner, robot = ctx.base, ctx.arm, ctx.planner, ctx.robot
    spec = OBJECTS[name]
    log(f"\n----- {name} -> {spec['bin']}  [{mode}] -----")
    if ctx.perception is not None and ctx.perception.ok:
        ctx.perception.scan()                           # refresh what the cameras see
    bx0, by0 = BINS[spec["bin"]]
    r = pick_with_retries(ctx, name, spec, ref=(bx0, by0 + PRE_DOCK_DISTANCE))
    if not r["held"]:
        log(f"  pickup of {name} failed - skipping this object")
        arm.go_home()
        return dict(name=name, result="PICKUP_FAILED")
    log("[3] carry pose")
    arm.to_carry_pose(spec)
    base.rotate_to(-math.pi / 2)                        # face the bin (-Y) before the tracked leg

    bx, by = BINS[spec["bin"]]
    pre, dock = (bx, by + PRE_DOCK_DISTANCE), (bx, by + DOCK_DISTANCE)
    x, y, _ = base.position()

    def plan_to_dock(start, extra=()):
        for rad in (CARRY_RADIUS, 0.50, 0.42, 0.35):
            cl = planner.plan(start, pre, rad, ignore=(name,), extra=extra,
                              free_radius=(0.45 if extra else 0.0))
            if cl is not None:
                return ex.simplify([start] + cl + [dock])
        return None

    pts = plan_to_dock((x, y))
    if pts is None:
        log("  ERROR: no path to the bin")
        return dict(name=name, result="NO_PATH")
    log(f"[4] tracked transport + docking ({mode}): first A* path has {len(pts)} vertices")
    # nominal route from the object's KNOWN initial position (experiment design, identical in every run):
    # the unexpected obstacles are placed on / near this route, so cases 2 and 3 get the same obstacles
    import experiments as _e
    o0 = _e.INITIAL_WASTE[name]
    ang = math.atan2(pre[1] - o0[1], pre[0] - o0[0])
    R0 = ARM_BASE_X + spec["r_des"]
    nominal = plan_to_dock((o0[0] + R0 * math.cos(ang), o0[1] + R0 * math.sin(ang)))
    hdg = base.heading()                                # planned heading = heading at the start of the leg
    lg, info = ex.track_path(robot, ctx.node, base, ctx.waste, mode, ctx.dt, pts, hdg, ignore=(name,),
                             perception=ctx.perception,
                             replan_fn=lambda xm, ym, obs: plan_to_dock((xm, ym), obs),
                             optimal_fn=lambda obs: ex.polyline_length(plan_to_dock((x, y), obs) or pts),
                             radius=CARRY_RADIUS, scenario_pts=nominal)
    x, y, _ = base.position()
    log(f"  arrived at ({x:.3f},{y:.3f}); dock point ({dock[0]:.3f},{dock[1]:.3f}); "
        f"distance to bin centre {y - by:.3f} m (docked = {DOCK_DISTANCE})")
    log("[5] release over bin")
    p = arm.place(spec, ctx.waste[name], spec["bin"])
    result = "INSIDE_BIN" if p["released"] else "MISSED_BIN"
    if p["released"] and ctx.perception is not None:
        ctx.perception.forget(name)
    log(f"  SORTING RESULT ({name}): {result}")
    base.move_body(-0.40)
    ex.remove_obstacles(info, ctx.perception)           # next leg starts with a clear arena
    ex.finish_run(lg, (mode, name), files, "carry_performance_summary.csv", result, info["obstacles"])
    return dict(name=name, result=result)


def run_carry_experiment(ctx, mode):
    import experiments as ex
    from data_logger import carry_files
    if mode not in ex.MODES:
        raise ValueError(f"TEST_MODE must be one of {ex.MODES}")
    log(f"\n=========== CARRY EXPERIMENT: {mode} ===========")
    files = carry_files()
    video = ex.start_video(ctx.robot, ex.CARRY_VIDEO_NAMES[mode])
    order = look_and_plan_order(ctx, CARRY_OBJECTS)
    results = [carry_leg(ctx, n, mode, ex, files) for n in order]
    log("\n===== CARRY EXPERIMENT SUMMARY =====")
    for r in results:
        log(f"  {r['name']:16s} {r['result']}")
    print_perception_stats(ctx)
    ex.stop_video(ctx.robot, ctx.dt, video)
    log("Now: File > Reload World (AFTER the video is saved), change TEST_MODE in config.py, run the next test.")


# ------------------------------------------------------------------ main
if __name__ == "__main__":
    robot = Supervisor()
    dt = int(robot.getBasicTimeStep())
    node = robot.getFromDef("YOUBOT")
    waste = {n: robot.getFromDef(n) for n in OBJECTS}
    base = Base(robot, node, dt)
    arm = Arm(robot, base, dt)
    perception = None
    if PERCEPTION_ENABLED:
        from perception import Perception
        perception = Perception(robot, base, dt, waste)
    # the A* map is built from what the cameras have SEEN (Supervisor positions only if no perception)
    planner = GridPlanner(waste, xy_fn=(perception.object_xy if (perception is not None and perception.ok) else None))
    log(f"RUN_MODE = {RUN_MODE}   TEST_MODE = {TEST_MODE}   perception = "
        f"{'none' if perception is None else ('REAL cameras' if perception.real else 'SIMULATED sensor')}")
    ctx = Ctx(robot, node, base, arm, planner, waste, perception, dt)
    for _ in range(10):
        robot.step(dt)
    p = base.position()
    log(f"Robot start: ({p[0]:.3f},{p[1]:.3f},{p[2]:.3f}) heading {math.degrees(base.heading()):.1f} deg")

    if RUN_MODE == "EXPERIMENT":
        import experiments
        base.calibrate_rotation()
        experiments.run_experiment(robot, node, base, waste, TEST_MODE, dt, perception)
        while robot.step(dt) != -1:
            pass
        raise SystemExit

    arm.go_home()
    arm.open_gripper(0.08)
    base.calibrate_rotation()
    if RUN_MODE == "CARRY_EXPERIMENT":
        run_carry_experiment(ctx, TEST_MODE)
        while robot.step(dt) != -1:
            pass
        raise SystemExit

    # ---- DEMO: look, classify, plan, pick, carry, sort  (recorded as the final integrated video)
    import experiments as ex
    video = ex.start_video(robot, DEMO_VIDEO_NAME)
    t_demo = robot.getTime()
    order = look_and_plan_order(ctx, SEQUENCE)
    results = [process(ctx, n) for n in order]
    for i, r in enumerate(results):                    # second pass for any failure
        if not r["placed"]:
            log(f"\n##### SECOND PASS for {r['name']} (first try: {r['why']}) #####")
            if perception is not None and perception.ok:
                perception.scan()
            results[i] = process(ctx, r["name"])
    log("\n===== SUMMARY =====")
    for r in results:
        log(f"  {r['name']:16s} picked={r['picked']}  placed={r['placed']}  ({r['why']})")
    log(f"  sorted correctly: {sum(1 for r in results if r['placed'])} of {len(results)}   "
        f"simulated time {robot.getTime() - t_demo:.1f} s")
    print_perception_stats(ctx)
    ex.stop_video(robot, dt, video)
    log("DEMO finished.")
    while robot.step(dt) != -1:
        pass
