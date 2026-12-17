"""
perception.py  -  the robot's eyes.

SOURCE of the detections (config.PERCEPTION_SOURCE):
  * REAL Webots cameras (worlds/waste_sorting_world_camera.wbt): the camera IMAGES are processed
    in vision.py - colour segmentation, blobs, ground-plane ranging, colour classification.
    No Webots Recognition, no ground truth inside the detector.
  * SIMULATED camera sensor (the world has no cameras, or PERCEPTION_SOURCE = "SIMULATED"):
    a 4-camera ring is modelled - an object is "seen" when it is inside a camera's field of view
    and range, and its position gets Gaussian noise that grows with distance.
    (Limitation: no image, no occlusion.)  The first result set was recorded with this model.

What this module offers the mission:
  scan()          look all around (turns on the spot with real cameras), return {class: (x, y)}
  observe(pose)   one look; updates the waste estimates; returns all detections
  refine(name)    close-range look at full image resolution before grasping
  obstacles(dets) orange obstacles seen within range -> (x, y, half)
  sweep()         full turn to look for obstacles (used when only the front camera exists)
Robot pose comes from the Supervisor (stand-in for odometry / localisation).
Ground truth is used ONLY to print the camera error (evaluation) and for the one-time left/right
sign check of the camera frame (like a calibration with known landmarks).
"""
import math
import random
from config import *

try:
    import vision
except Exception as _e:              # vision.py missing -> only the simulated sensor works
    vision = None
    print(f"[PERCEPTION] vision.py could not be imported: {_e}")


class Perception:
    def __init__(self, robot, base, dt_ms, truth_nodes=None):
        self.robot, self.base, self.dt = robot, base, dt_ms
        self.truth = truth_nodes or {}
        self.cams = []                                   # list of (device, vision.CameraModel)
        src = PERCEPTION_SOURCE.upper()
        if src in ("AUTO", "CAMERA", "WEBOTS") and vision is not None:
            for name, mx, my, mz, yaw, pitch in REAL_CAMERAS:
                dev = robot.getDevice(name)
                if dev is None:
                    continue
                dev.enable(CAMERA_PERIOD_MS)
                model = vision.CameraModel(name, dev.getWidth(), dev.getHeight(), dev.getFov(),
                                           mx, my, mz, yaw, pitch)
                self.cams.append((dev, model))
        self.use_sim = (src == "SIMULATED") or (src == "AUTO" and len(self.cams) == 0)
        self.ok = True if self.use_sim else len(self.cams) > 0
        self.rng = random.Random(EXPERIMENT_SEED + 7)
        self.sim_obstacles = []
        self.lat_sign = 1
        self.estimates = {}                              # class name -> dict(xy, range)
        self.camera_errors = []                          # (name, error m, range m) printed at the end
        if self.use_sim:
            print("[PERCEPTION] no real cameras used -> SIMULATED 4-camera sensor model "
                  f"(FOV {math.degrees(SIM_CAMERA_FOV):.0f} deg each, range {SIM_CAMERA_RANGE} m, "
                  f"noise {SIM_CAMERA_NOISE * 1000:.0f} mm + {SIM_CAMERA_NOISE_PER_M * 1000:.0f} mm per metre)")
        elif self.ok:
            for _, m in self.cams:
                print(f"[PERCEPTION] REAL camera '{m.name}': {m.W}x{m.H} px, FOV {math.degrees(m.fov):.0f} deg, "
                      f"mounted at ({m.mx:.2f},{m.my:.2f},{m.mz:.2f}) yaw {math.degrees(m.yaw):.0f} deg "
                      f"tilt {math.degrees(m.pitch):.0f} deg down -> image processing in vision.py")
        else:
            print("WARNING: no usable camera - falling back to Supervisor positions.")

    # ------------------------------------------------------------ properties
    @property
    def real(self):
        return self.ok and not self.use_sim

    @property
    def needs_sweep(self):
        """True when the cameras do not cover the direction of travel (only a front camera)."""
        return self.real and (SWEEP_BEFORE_LEG or not any(m.name == "cam_left" for _, m in self.cams))

    @property
    def sense_every(self):
        return CAMERA_SENSE_EVERY if self.real else 2

    @property
    def obstacle_range(self):
        return OBSTACLE_SENSE_RANGE if self.real else SENSE_RANGE

    # ------------------------------------------------------------ obstacle registry (simulated sensor only)
    def sim_add(self, x, y, half):
        self.sim_obstacles.append((x, y, half))

    def sim_clear(self):
        self.sim_obstacles = []

    # ------------------------------------------------------------ helpers
    def _pose(self):
        x, y, _ = self.base.position()
        return (x, y, self.base.heading())

    def _wait_frames(self, n=None):
        n = n or max(2, int(math.ceil(CAMERA_PERIOD_MS / self.dt)) + 1)
        for _ in range(n):
            self.robot.step(self.dt)

    # ------------------------------------------------------------ raw detections
    def _detect_sim(self, pose):
        """Simulated sensor: objects inside a camera's FOV and range, with noise."""
        objs = []
        for name, nd in self.truth.items():
            t = nd.getField("translation").getSFVec3f()
            objs.append((name, t[0], t[1]))
        for (x, y, h) in self.sim_obstacles:
            objs.append(("OBSTACLE", x, y))
        bx, by, bh = pose
        out = {}
        for k, (label, ox, oy) in enumerate(objs):
            for name, mx, my, yaw in CAMERAS:
                c, s = math.cos(bh), math.sin(bh)
                cx, cy = bx + c * mx - s * my, by + s * mx + c * my
                h = bh + yaw
                dx, dy = ox - cx, oy - cy
                f, l = dx * math.cos(h) + dy * math.sin(h), -dx * math.sin(h) + dy * math.cos(h)
                rng = math.hypot(f, l)
                if f > 0.05 and rng <= SIM_CAMERA_RANGE and abs(math.atan2(l, f)) < SIM_CAMERA_FOV / 2:
                    sig = SIM_CAMERA_NOISE + SIM_CAMERA_NOISE_PER_M * rng      # noise grows with distance
                    f2, l2 = f + self.rng.gauss(0, sig), l + self.rng.gauss(0, sig)
                    wx = cx + f2 * math.cos(h) - l2 * math.sin(h)
                    wy = cy + f2 * math.sin(h) + l2 * math.cos(h)
                    if k not in out or rng < out[k]["range"]:
                        out[k] = dict(label=label, xy=(wx, wy), range=rng, cam=name)
        return list(out.values())

    def _images(self):
        return [(dev.getImage(), m) for dev, m in self.cams]

    def _detect_images(self, images, pose, stride, lat_sign=None, only=None):
        lat = self.lat_sign if lat_sign is None else lat_sign
        rz = self.base.position()[2]
        dets = []
        for img, m in images:
            if only is not None and m.name != only:
                continue
            dets += vision.detect(img, m, pose, rz, stride, lat, debug=VISION_DEBUG)
        return dets

    def _detect(self, pose, stride=None, only=None):
        if self.use_sim:
            return self._detect_sim(pose)
        return self._detect_images(self._images(), pose, stride or CAMERA_STRIDE, only=only)

    def _update(self, dets):
        best = {}
        for d in dets:
            if d["label"] == "OBSTACLE":
                continue
            if d["label"] not in best or d["range"] < best[d["label"]]["range"]:
                best[d["label"]] = d
        for label, d in best.items():
            self.estimates[label] = dict(xy=d["xy"], range=d["range"])

    # ------------------------------------------------------------ public API
    def observe(self, pose=None, stride=None):
        """Read the cameras; update waste estimates; return the detection list."""
        pose = pose or self._pose()
        dets = self._detect(pose, stride)
        self._update(dets)
        return dets

    def sweep(self):
        """Turn on the spot in SWEEP_STOPS steps and look; return the obstacles seen (x, y, half)."""
        h0 = self.base.heading()
        seen = []
        step = 2 * math.pi / SWEEP_STOPS
        for k in range(SWEEP_STOPS):
            self.base.rotate_to(h0 + k * step, tol=math.radians(3.0), speed_max=SWEEP_SPEED)
            self._wait_frames()
            for ob in self.obstacles(self.observe()):
                if not any(math.hypot(ob[0] - s[0], ob[1] - s[1]) < 0.6 for s in seen):
                    seen.append(ob)
        self.base.rotate_to(h0, speed_max=SWEEP_SPEED)
        return seen

    def refine(self, name, n=3):
        """Close-range look before grasping (robot standing still): front camera, FULL resolution."""
        xs, ys, rng = [], [], 0.0
        for _ in range(n):
            self._wait_frames()
            pose = self._pose()
            dets = (self._detect_sim(pose) if self.use_sim
                    else self._detect_images(self._images(), pose, 1, only="cam_front"))
            for d in dets:
                if d["label"] == name:
                    xs.append(d["xy"][0]); ys.append(d["xy"][1]); rng = d["range"]
        if xs:
            self.estimates[name] = dict(xy=(sum(xs) / len(xs), sum(ys) / len(ys)), range=rng)
        elif self.real:
            print(f"[PERCEPTION] {name}: not visible to the front camera at close range")
        return self.object_xy(name)

    def obstacles(self, dets, max_range=None):
        max_range = max_range or self.obstacle_range
        return [(d["xy"][0], d["xy"][1], OBSTACLE_SIZE / 2.0)
                for d in dets if d["label"] == "OBSTACLE" and d["range"] <= max_range]

    def obstacle_dets(self, dets, max_range=None):
        """Like obstacles() but keeps the range and whether the box was cut by the image border:
        (x, y, half, range, cut).  A cut box gives a less reliable centre."""
        max_range = max_range or self.obstacle_range
        return [(d["xy"][0], d["xy"][1], OBSTACLE_SIZE / 2.0, d["range"], bool(d.get("edge", False)))
                for d in dets if d["label"] == "OBSTACLE" and d["range"] <= max_range]

    def scan(self):
        """Look all around, return {class: (x, y)}."""
        self._wait_frames()
        if self.use_sim:
            self.observe()
            return {label: e["xy"] for label, e in self.estimates.items()}
        h0 = self.base.heading()
        stops = []
        step = 0.87                                          # ~50 deg: overlap with the 69 deg camera FOV
        for k in range(8):
            self.base.rotate_to(h0 + k * step, tol=math.radians(2.0), speed_max=SWEEP_SPEED)
            self._wait_frames()
            stops.append((self._pose(), self._images()))
        self.base.rotate_to(h0, speed_max=SWEEP_SPEED)
        self._calibrate(stops)
        for pose, images in stops:                           # nearest view of each object wins
            self._update(self._detect_images(images, pose, CAMERA_STRIDE))
        return {label: e["xy"] for label, e in self.estimates.items()}

    def _calibrate(self, stops):
        """One-time check of the image left/right sign against the known waste positions."""
        if not self.truth or getattr(self, "_calibrated", False):
            return
        res = {}
        for sign in (1, -1):
            errs = []
            for pose, images in stops:
                for d in self._detect_images(images, pose, CAMERA_STRIDE, lat_sign=sign):
                    nd = self.truth.get(d["label"])
                    if nd is not None:
                        t = nd.getField("translation").getSFVec3f()
                        errs.append(math.hypot(d["xy"][0] - t[0], d["xy"][1] - t[1]))
            if errs:
                res[sign] = (math.sqrt(sum(e * e for e in errs) / len(errs)), len(errs))
        if not res:
            print("[PERCEPTION] WARNING: the cameras did not detect any waste during the look-around. "
                  "Set VISION_DEBUG = True in config.py and send me the console.")
            return
        best = min(res, key=lambda s: res[s][0])
        self.lat_sign = best
        self._calibrated = True
        txt = ", ".join(f"sign {s:+d}: rms {v[0] * 100:.1f} cm on {v[1]} detections" for s, v in res.items())
        print(f"[PERCEPTION] camera frame check ({txt}) -> using sign {best:+d}")

    def forget(self, name):
        """The object has been delivered: it is no longer an obstacle on the map."""
        self.estimates.pop(name, None)

    def object_xy(self, name):
        e = self.estimates.get(name)
        return None if e is None else e["xy"]

    def check_against_truth(self, name):
        e, node = self.estimates.get(name), self.truth.get(name)
        if e is None or node is None:
            return None
        t = node.getField("translation").getSFVec3f()
        err = math.hypot(e["xy"][0] - t[0], e["xy"][1] - t[1])
        self.camera_errors.append((name, err, e["range"]))
        print(f"[PERCEPTION] {name}: camera estimate ({e['xy'][0]:.3f},{e['xy'][1]:.3f}) vs truth "
              f"({t[0]:.3f},{t[1]:.3f}) -> error {err * 100:.1f} cm (range {e['range']:.2f} m)")
        return err
