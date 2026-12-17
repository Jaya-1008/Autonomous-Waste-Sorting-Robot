"""
manipulation.py  -  arm control, gripper, IK-based pick and place with
sensor / Supervisor verification.

Nothing is teleported.  "Held" is decided from
  (1) finger stall width   (fingers stopped on something of the right size)
  (2) lift test            (object rises with the gripper and stays close to
                            the gripper point computed by forward kinematics)
"""
import math
from config import *
from arm_kinematics import (solve_ik, planar_ik, planar_path, planar_fk,
                            fk_local, pose_clear, within_limits)


def deg(r):
    return math.degrees(r)


class Arm:
    def __init__(self, robot, base, time_step):
        self.robot, self.base, self.dt = robot, base, time_step
        self.motors, self.sensors = [], []
        for i in range(1, 6):
            m = robot.getDevice(f"arm{i}")
            s = robot.getDevice(f"arm{i}sensor")
            s.enable(time_step)
            m.setVelocity(ARM_MAX_SPEED)
            self.motors.append(m)
            self.sensors.append(s)
        self.fl, self.fr = robot.getDevice("finger::left"), robot.getDevice("finger::right")
        self.fls = robot.getDevice("finger::leftsensor")
        self.frs = robot.getDevice("finger::rightsensor")
        for s in (self.fls, self.frs):
            if s:
                s.enable(time_step)
        for f in (self.fl, self.fr):
            f.setVelocity(FINGER_SPEED)
            f.setAvailableForce(GRIP_FORCE)
        self.finger_max = min(self.fl.getMaxPosition(), FINGER_MAX)
        if self.fl.getMaxPosition() < 0.05:
            print("WARNING: finger maxPosition is only "
                  f"{self.fl.getMaxPosition():.3f} m. Install the patched Youbot.proto, "
                  "otherwise the bottle (8 cm) cannot fit between the fingers.")
        self.pitch = 90 * D2R          # tool pitch used for the current object

    # ------------------------------------------------------------ joints
    def joints(self):
        return [s.getValue() for s in self.sensors]

    def _clip(self, q):
        return [min(max(q[i], JOINT_LIMITS[i][0]), JOINT_LIMITS[i][1]) for i in range(5)]

    def move_joints(self, target, label="", tol=ARM_TOLERANCE, timeout_s=25.0):
        """Command all joints, scaled so they arrive together.  Returns True
        ONLY if every joint SENSOR is within `tol` radians of its target."""
        target = self._clip(target)
        cur = self.joints()
        dur = max(0.4, max(abs(t - c) for t, c in zip(target, cur)) / ARM_MAX_SPEED)
        for m, t, c in zip(self.motors, target, cur):
            m.setVelocity(max(0.02, abs(t - c) / dur))
            m.setPosition(t)
        stable = 0
        for _ in range(int(timeout_s * 1000 / self.dt)):
            if self.robot.step(self.dt) == -1:
                return False
            err = [abs(s.getValue() - t) for s, t in zip(self.sensors, target)]
            stable = stable + 1 if max(err) < tol else 0
            if stable >= 3:
                return True
        j = self.joints()
        print(f"  WARNING: arm move '{label}' did not converge. "
              f"measured={[round(v, 3) for v in j]} rad, target={[round(v, 3) for v in target]} rad, "
              f"worst error={max(err):.3f} rad ({deg(max(err)):.1f} deg)")
        return False

    def follow(self, path, label=""):
        for k, q in enumerate(path):
            if not self.move_joints(q, f"{label}[{k}]", tol=0.03):
                return False
        return True

    def go_home(self):
        return self.move_joints(ARM_HOME, "home")

    # ------------------------------------------------------------ gripper
    def _fingers(self):
        return (self.fls.getValue() if self.fls else 0.0,
                self.frs.getValue() if self.frs else 0.0)

    def _set_fingers(self, s):
        s = min(max(s, 0.0), self.finger_max)
        self.fl.setPosition(s)
        self.fr.setPosition(s)

    def _wait_fingers(self, max_steps=150):
        last, still = None, 0
        for _ in range(max_steps):
            self.robot.step(self.dt)
            cur = sum(self._fingers())
            if last is not None and abs(cur - last) < 0.00015:
                still += 1
                if still >= 8:
                    break
            else:
                still = 0
            last = cur

    def open_gripper(self, diameter):
        s = (diameter + 2 * OPEN_CLEARANCE - FINGER_PAD_GAP) / 2
        self._set_fingers(s)
        self._wait_fingers()
        sl, sr = self._fingers()
        print(f"  gripper open: tip gap = {FINGER_PAD_GAP + sl + sr:.3f} m (object {diameter:.3f} m)")
        if FINGER_PAD_GAP + sl + sr < diameter + 0.004:
            print("  WARNING: gripper cannot open wide enough for this object")

    def close_on(self, diameter):
        """Squeeze gently; report whether the fingers stalled on the object."""
        s_cmd = max(0.0, (diameter - FINGER_PAD_GAP) / 2 - SQUEEZE)
        self._set_fingers(s_cmd)
        self._wait_fingers()
        sl, sr = self._fingers()
        width = FINGER_PAD_GAP + sl + sr
        empty_width = FINGER_PAD_GAP + 2 * s_cmd
        stalled = width > empty_width + 0.004 and diameter - 0.008 < width < diameter + 0.025
        print(f"  gripper closed: width={width:.3f} m, empty-close width={empty_width:.3f} m, "
              f"object={diameter:.3f} m -> {'STALLED ON OBJECT' if stalled else 'nothing held'}")
        return stalled

    # ------------------------------------------------------------ geometry
    def g_world(self, depth):
        """Gripper point from the MEASURED joint angles (forward kinematics)."""
        return self.base.local_to_world(fk_local(self.joints(), depth))

    # ------------------------------------------------------------ PICK
    def pick(self, spec, node, target_fn=None):
        D, depth0 = spec["diameter"], spec["depth"]
        for attempt in range(1, 3):
            depth = depth0 - 0.006 * (attempt - 1)      # 2nd chance: object a little deeper between the fingers
            self.depth_used = depth
            print(f" -- grasp attempt {attempt} (grip depth {depth:.3f} m)")
            obj_true = node.getField("translation").getSFVec3f()       # ground truth: used only to CHECK results
            obj = list(obj_true)
            if target_fn is not None:                                   # the robot's own (camera) estimate
                est = target_fn()
                if est is not None:
                    obj = [est[0], est[1], est[2]]
                    print(f"  target from CAMERA: ({obj[0]:.3f},{obj[1]:.3f}); truth is "
                          f"{math.hypot(obj[0] - obj_true[0], obj[1] - obj_true[1]) * 100:.1f} cm away")
            g_w = (obj[0], obj[1], obj[2] + spec["dz"])
            g_l = self.base.world_to_local(g_w)
            bz = self.base.position()[2]
            sol = solve_ik(g_l, depth, spec["pitches"], bz)
            if sol is None:
                print(f"  IK: grasp point {tuple(round(v, 3) for v in g_l)} (robot frame) is NOT reachable "
                      "with the allowed tool pitches. Robot must reposition.")
                return {"held": False, "reason": "unreachable"}
            th1, r, z, pitch = sol["joints"][0], sol["r"], sol["z"], sol["pitch"]
            self.pitch = pitch
            print(f"  IK solution: joints={[round(v, 3) for v in sol['joints']]} rad, "
                  f"tool pitch={deg(pitch):.0f} deg, limit margin={sol['margin']:.2f} rad")
            chk = fk_local(sol["joints"], depth)
            print(f"  FK check: gripper point error = "
                  f"{math.dist(chk, g_l) * 1000:.2f} mm")

            self.open_gripper(D)
            # 1. rotate arm1 while the arm is still vertical (safe)
            if not self.move_joints([th1, 0, 0, 0, 0], "arm1 yaw"):
                return {"held": False, "reason": "arm1"}
            m = self.joints()[0]
            print(f"  arm1 target {th1:.3f} rad ({deg(th1):.1f} deg), measured {m:.3f} rad ({deg(m):.1f} deg)")
            # 2. pre-grasp pose + straight-line approach.  Candidate offsets
            #    (dr, dz) are tried in order until one is reachable AND the
            #    straight line from it to the grasp point is reachable.
            sa, ca = math.sin(pitch), math.cos(pitch)
            offsets = [(-APPROACH_DISTANCE * sa, -APPROACH_DISTANCE * ca),   # back along tool axis
                       (-0.08, 0.11), (-0.06, 0.13), (-0.05, 0.16), (-0.04, 0.19)]
            pre = path = None
            for dr, dz in offsets:
                rp, zp = r + dr, z + dz
                cand = solve_ik((ARM_BASE_X + rp * math.cos(th1), rp * math.sin(th1), zp),
                                depth, [pitch], bz, prev=sol["joints"])
                if cand is None:
                    continue
                pth = planar_path(th1, (rp, zp), (r, z), pitch, depth, bz, cand["joints"])
                if pth is not None:
                    pre, path = cand, pth
                    print(f"  pre-grasp offset (dr={dr:+.3f}, dz={dz:+.3f}) m")
                    break
            if pre is None:
                return {"held": False, "reason": "no reachable pre-grasp/approach"}
            if not self.move_joints(pre["joints"], "pre-grasp"):
                return {"held": False, "reason": "pregrasp motion"}
            if not self.follow(path, "approach"):
                return {"held": False, "reason": "approach"}
            g_fk = self.g_world(depth)
            o_now = node.getField("translation").getSFVec3f()
            moved = math.dist(o_now, obj_true)
            off = math.dist(g_fk, (o_now[0], o_now[1], o_now[2] + spec["dz"]))
            print(f"  after approach: gripper vs object grasp point {off * 1000:.1f} mm apart; "
                  f"object was pushed {moved * 100:.1f} cm during the approach")
            if off > 0.025:
                print("  object is NOT between the fingers (it was pushed) - not closing on air")
                self.open_gripper(D)
                self.go_home()
                for _ in range(40):
                    self.robot.step(self.dt)
                continue
            # 4. close and check stall
            stalled = self.close_on(D)
            z_before = node.getField("translation").getSFVec3f()[2]
            # 5. lift and prove the object comes with us
            lift = planar_path(th1, (r, z), (r, z + LIFT_HEIGHT), pitch, depth, bz, path[-1])
            lifted = lift is not None and self.follow(lift, "lift")
            for _ in range(30):
                self.robot.step(self.dt)
            p = node.getField("translation").getSFVec3f()
            gain = p[2] - z_before
            dist = math.dist((p[0], p[1], p[2] + spec["dz"]), self.g_world(depth))  # G sits dz above the object centre
            held = bool(stalled and lifted and gain > 0.07 and dist < 0.06)   # needs BOTH: fingers stalled on it AND it lifts
            print(f"  LIFT TEST: object rose {gain * 100:.1f} cm (need > 7), "
                  f"object-to-gripper distance {dist * 100:.1f} cm (need < 6), fingers stalled: {stalled} "
                  f"-> {'HELD' if held else 'NOT HELD'}")
            if held:
                self.lift_r, self.lift_z = r, z + LIFT_HEIGHT
                return {"held": True, "reason": "ok"}
            # recover: open, back off, go home, retry with fresh object position
            self.open_gripper(D)
            back = planar_path(th1, (r, z + (LIFT_HEIGHT if lifted else 0.0)),
                               (r + dr, z + dz), pitch, depth, bz, self.joints()) or []
            self.follow(back, "retreat")
            self.go_home()
            for _ in range(60):
                self.robot.step(self.dt)
        return {"held": False, "reason": "grasp failed twice"}

    # ------------------------------------------------------------ carry / place
    def to_carry_pose(self, spec):
        """Raise the held object ABOVE the bin-wall height and pull it in
        close to the body.  Driving/docking happens in this pose, so the
        object must clear the wall top (0.15 m) with margin."""
        depth, bz = self.depth_for(spec), self.base.position()[2]
        cur = planar_fk(*self.joints()[1:4], depth)["g"]
        tgt = (spec["carry_r"], spec["release_z"] - bz)
        cp = spec["carry_pitch"]
        path = planar_path(self.joints()[0], cur, tgt, self.pitch, depth, bz, self.joints(), pitch_end=cp)
        if path is not None and self.follow(path, "carry pose"):
            self.pitch = cp
        else:
            path = planar_path(self.joints()[0], cur, tgt, self.pitch, depth, bz, self.joints())
            if path is None or not self.follow(path, "carry pose"):
                print("  WARNING: carry pose not reachable - object may hit the bin wall")
                return False
        g = self.g_world(depth)
        print(f"  carry pose: gripper height {g[2]:.3f} m, object bottom about "
              f"{g[2] - spec['dz'] - spec['half_height']:.3f} m (wall top {BIN_WALL_TOP})")
        return True

    def depth_for(self, spec):
        """Grip depth actually used for the object currently held."""
        return getattr(self, "depth_used", None) or spec["depth"]

    def place(self, spec, node, bin_name):
        depth = self.depth_for(spec)
        bz = self.base.position()[2]
        bx, by = BINS[bin_name]
        # 1. where is the object REALLY, relative to the gripper point?
        o = node.getField("translation").getSFVec3f()
        g0 = self.g_world(depth)
        ex, ey = o[0] - g0[0], o[1] - g0[1]
        print(f"  object offset from gripper point: ({ex * 100:+.1f}, {ey * 100:+.1f}) cm (horizontal)")
        # 2. put the GRIPPER where the OBJECT will end up over the bin
        aim = (bx, by + BIN_AIM)
        g_l = self.base.world_to_local((aim[0] - ex, aim[1] - ey, self.base.position()[2]))
        dx, dy = g_l[0] - ARM_BASE_X, g_l[1]
        th1 = max(-0.6, min(0.6, math.atan2(dy, dx)))
        r = max(0.30, min(spec["release_r"], math.hypot(dx, dy)))
        tgt = (r, spec["release_z"] - bz)
        print(f"  release target: arm1 {deg(th1):+.1f} deg, reach {r:.3f} m, gripper height "
              f"{spec['release_z']:.2f} m")
        if abs(th1 - self.joints()[0]) > 0.01:
            self.move_joints([th1] + self.joints()[1:], "arm1 aim")
        cur = planar_fk(*self.joints()[1:4], depth)["g"]
        path = planar_path(th1, cur, tgt, self.pitch, depth, bz, self.joints())
        if path is None:
            for p in (self.pitch - 5 * D2R, self.pitch + 5 * D2R, self.pitch - 10 * D2R):
                path = planar_path(th1, cur, tgt, p, depth, bz, self.joints())
                if path:
                    self.pitch = p
                    break
        if path is None or not self.follow(path, "over bin"):
            print("  could not reach the release pose")
            return {"released": False, "reason": "release pose"}
        o = node.getField("translation").getSFVec3f()
        print(f"  BEFORE RELEASE: object at ({o[0]:.3f},{o[1]:.3f},{o[2]:.3f}); bin centre ({bx},{by}); "
              f"offset ({o[0] - bx:+.3f},{o[1] - by:+.3f}) (inner half-width {BIN_HALF_INNER}); "
              f"object bottom {o[2] - spec['half_height']:.3f} m vs wall top {BIN_WALL_TOP}")
        self.open_gripper(spec["diameter"])
        for _ in range(int(2500 / self.dt)):
            self.robot.step(self.dt)
        p = node.getField("translation").getSFVec3f()
        inside = (abs(p[0] - bx) < BIN_HALF_INNER and abs(p[1] - by) < BIN_HALF_INNER
                  and p[2] < BIN_WALL_TOP + 0.5 * spec["half_height"] + 0.04)
        print(f"  RELEASE TEST: object at ({p[0]:.2f},{p[1]:.2f},{p[2]:.2f}) -> "
              f"{'INSIDE ' + bin_name if inside else 'NOT in bin'}")
        # Leave UPWARDS and backwards (diagonal) - a flat horizontal retreat
        # would drag the object with the palm/fingers and knock it over.
        g_now = planar_fk(*self.joints()[1:4], depth)["g"]
        for up in (0.08, 0.06, 0.04, 0.02, 0.0):
            back = planar_path(th1, g_now, (spec["carry_r"], g_now[1] + up),
                               self.pitch, depth, bz, self.joints())
            if back:
                print(f"  leaving diagonally (up {up * 100:.0f} cm)")
                self.follow(back, "retract")
                break
        self.go_home()
        for _ in range(int(1500 / self.dt)):
            self.robot.step(self.dt)
        p = node.getField("translation").getSFVec3f()
        m_in = BIN_HALF_INNER - 0.025
        final = (abs(p[0] - bx) < m_in and abs(p[1] - by) < m_in
                 and p[2] < BIN_FLOOR_TOP + spec["half_height"] + 0.03)
        print(f"  FINAL STATE (after arm left): object at ({p[0]:.2f},{p[1]:.2f},{p[2]:.2f}) -> "
              f"{'RESTING INSIDE ' + bin_name if final else 'NOT resting inside the bin'}")
        inside = inside and final
        return {"released": inside, "reason": "ok" if inside else "outside bin"}
