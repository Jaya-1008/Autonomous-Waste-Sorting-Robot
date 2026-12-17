"""
arm_kinematics.py  -  forward / inverse kinematics of the KUKA YouBot arm.

Geometry check (from Youbot.proto):
  arm1 : axis +Z               -> yaw of the whole arm
  arm2,3,4 : axis (0,-1,0)     -> three parallel pitch joints
  arm5 : axis +Z               -> wrist roll (kept at 0)
Because arm2/3/4 are parallel, after arm1 yaws the arm the remaining
three joints move in ONE vertical plane.  A rotation of +theta about
(0,-1,0) tilts a vertical link BACKWARDS, so tilt-from-vertical (towards
forward) is  a = -(sum of angles).  This is verified against the Webots
YouBot demo pose [0,-0.97,-1.55,-0.61,0] (tool pointing at the floor).

Planar frame:  r = distance from the arm axis (forward), z = height above
the robot origin.  Tool direction u = (sin a3, cos a3).
"""
import math
from config import *


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def planar_fk(t2, t3, t4, depth):
    """Return key points (r,z) of J2, J3, J4, wrist, G, fingertip."""
    a1, a2, a3 = -t2, -(t2 + t3), -(t2 + t3 + t4)
    j2 = (J2_R, J2_Z)
    j3 = (j2[0] + L2 * math.sin(a1), j2[1] + L2 * math.cos(a1))
    j4 = (j3[0] + L3 * math.sin(a2), j3[1] + L3 * math.cos(a2))
    wr = (j4[0] + L4 * math.sin(a3), j4[1] + L4 * math.cos(a3))
    g = (wr[0] + depth * math.sin(a3), wr[1] + depth * math.cos(a3))
    tip = (wr[0] + 0.137 * math.sin(a3), wr[1] + 0.137 * math.cos(a3))
    return {"j2": j2, "j3": j3, "j4": j4, "wrist": wr, "g": g, "tip": tip,
            "pitch": a3}


def fk_local(joints, depth):
    """Grasp point G in the ROBOT frame (x fwd, y left, z up)."""
    p = planar_fk(joints[1], joints[2], joints[3], depth)
    r, z = p["g"]
    return (ARM_BASE_X + r * math.cos(joints[0]),
            r * math.sin(joints[0]), z)


def joint_margin(joints):
    return min(min(joints[i] - JOINT_LIMITS[i][0], JOINT_LIMITS[i][1] - joints[i])
               for i in range(4))


def within_limits(joints, tol=0.0):
    return all(JOINT_LIMITS[i][0] - tol <= joints[i] <= JOINT_LIMITS[i][1] + tol
               for i in range(5))


def planar_ik(r, z, pitch, depth):
    """All (t2,t3,t4) solutions (2 elbow branches) - NOT limit-filtered."""
    off = L4 + depth
    j4 = (r - off * math.sin(pitch), z - off * math.cos(pitch))
    vx, vz = j4[0] - J2_R, j4[1] - J2_Z
    d = math.hypot(vx, vz)
    if d > L2 + L3 - 1e-6 or d < abs(L2 - L3) + 1e-6:
        return []
    phi = math.atan2(vx, vz)
    ca = (L2 * L2 + d * d - L3 * L3) / (2 * L2 * d)
    al = math.acos(max(-1.0, min(1.0, ca)))
    out = []
    for s in (+1, -1):
        a1 = phi + s * al
        j3 = (J2_R + L2 * math.sin(a1), J2_Z + L2 * math.cos(a1))
        a2 = math.atan2(j4[0] - j3[0], j4[1] - j3[1])
        out.append((wrap(-a1), wrap(a1 - a2), wrap(a2 - pitch)))
    return out


def pose_clear(joints, depth, base_height):
    """Cheap self/floor collision screen using FK key points."""
    p = planar_fk(joints[1], joints[2], joints[3], depth)
    for name in ("j3", "j4", "wrist", "g", "tip"):
        r, z = p[name]
        if z + base_height < 0.03:                 # floor
            return False
        x_local = ARM_BASE_X + r                   # (planar, yaw ignored)
        if r < 0.30 and z < 0.03 and abs(x_local) < 0.30:   # robot body top
            return False
    return True


def solve_ik(target_local, depth, pitches, base_height, prev=None):
    """
    target_local : (x,y,z) of G in robot frame.
    Returns dict(joints=[t1..t5], pitch, margin) or None.
    Best = largest distance from joint limits (closest to `prev` if given).
    """
    dx, dy, z = target_local[0] - ARM_BASE_X, target_local[1], target_local[2]
    r = math.hypot(dx, dy)
    th1 = math.atan2(dy, dx) if r > 1e-3 else 0.0
    if not (JOINT_LIMITS[0][0] <= th1 <= JOINT_LIMITS[0][1]):
        return None
    # Pitches are listed in order of preference.  Take the first pitch that
    # has a solution with a comfortable joint-limit margin (>= 0.05 rad);
    # if none does, fall back to the best margin overall.
    fallback = None
    for pitch in pitches:
        cands = []
        for t2, t3, t4 in planar_ik(r, z, pitch, depth):
            j = [th1, t2, t3, t4, 0.0]
            if not within_limits(j) or not pose_clear(j, depth, base_height):
                continue
            m = joint_margin(j)
            cost = (sum(abs(a - b) for a, b in zip(j[1:4], prev[1:4]))
                    if prev is not None else -m)
            cands.append((cost, m, dict(joints=j, pitch=pitch, margin=m, r=r, z=z)))
        if not cands:
            continue
        cands.sort(key=lambda c: c[0])
        if cands[0][1] >= 0.05:
            return cands[0][2]
        if fallback is None or cands[0][1] > fallback[1]:
            fallback = cands[0]
    return None if fallback is None else fallback[2]


def planar_path(th1, p0, p1, pitch, depth, base_height, prev_joints, step=CART_STEP, pitch_end=None):
    """
    Straight line in the arm plane from p0=(r,z) to p1=(r,z), fixed tool
    pitch.  Returns list of joint vectors, or None if any point is
    unreachable (limits / clearance).  Branch is chosen for continuity.
    """
    pitch_end = pitch if pitch_end is None else pitch_end
    n = max(2, int(max(math.hypot(p1[0] - p0[0], p1[1] - p0[1]) / step,
                       abs(pitch_end - pitch) / 0.05)) + 1)
    path, prev = [], prev_joints
    for k in range(1, n + 1):
        f = k / n
        r = p0[0] + f * (p1[0] - p0[0])
        z = p0[1] + f * (p1[1] - p0[1])
        best = None
        pk = pitch + f * (pitch_end - pitch)
        for t2, t3, t4 in planar_ik(r, z, pk, depth):
            j = [th1, t2, t3, t4, 0.0]
            if not within_limits(j) or not pose_clear(j, depth, base_height):
                continue
            c = sum(abs(a - b) for a, b in zip(j[1:4], prev[1:4]))
            if best is None or c < best[0]:
                best = (c, j)
        if best is None:
            return None
        path.append(best[1])
        prev = best[1]
    return path
