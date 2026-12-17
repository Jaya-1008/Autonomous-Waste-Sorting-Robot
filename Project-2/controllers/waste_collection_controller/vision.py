"""
vision.py  -  REAL camera image processing (pure Python, no numpy, no Webots Recognition,
no deep learning).  Used by perception.py when the world contains the robot cameras.

Pipeline for one camera image
  1. read the raw BGRA pixels that Webots renders
  2. classify every pixel by colour (hue / saturation / brightness rules):
        BLUE    -> plastic bottle          ORANGE  -> unexpected obstacle
        RED     -> aluminium soda can (red printed label)
        WHITE   -> crumpled paper (low saturation)
        anything else (green floor, walls, sky, green/yellow bins) -> background
  3. group neighbouring pixels of the same class into blobs (connected components)
  4. monocular ranging on the ground plane: the LOWEST pixel row of a blob is where the
     object touches the floor.  With the known camera height and tilt, the ray through that
     pixel is intersected with the floor (z = 0).  This gives the object position without
     any depth sensor.
  5. object centre = floor point + object radius along the ray (cylinders), or the exact
     ellipsoid offset for the rounded paper wad.  The top row of the blob
     gives the object height, used as a sanity check (flat markers are rejected).
  6. filters: outside the arena, inside a bin footprint, the robot itself, too far,
     cut by the image border, implausible size.

Camera frame convention (Webots R2023b and later): x forward, y left, z up.
Image column u grows to the RIGHT (= -y), image row v grows DOWN (= -z).
perception.py checks the left/right sign once against the landmarks and flips it if needed.
"""
import math
from config import (VISION_NEUTRAL_SAT, VISION_COLOUR_SAT, VISION_MIN_V,
                    VISION_MAX_RANGE, BINS, BIN_HALF_OUTER, OBSTACLE_SIZE, WASTE_RADII)

BG, BLUE, ORANGE, NEUTRAL, RED = 0, 1, 2, 3, 4
LABEL = {BLUE: "PLASTIC_BOTTLE", ORANGE: "OBSTACLE", NEUTRAL: "CRUMPLED_PAPER", RED: "ALUMINIUM_CAN"}
PAPER_A, PAPER_C = 0.040, 0.055      # visual paper wad ~ ellipsoid: horizontal / vertical semi-axis (m)
RADIUS = {"PLASTIC_BOTTLE": WASTE_RADII["PLASTIC_BOTTLE"],
          "CRUMPLED_PAPER": WASTE_RADII["CRUMPLED_PAPER"],
          "ALUMINIUM_CAN": WASTE_RADII["ALUMINIUM_CAN"],
          "OBSTACLE": OBSTACLE_SIZE / 2.0}
# plausible (min, max) of visible height above the floor and of width, in metres
SHAPE = {"PLASTIC_BOTTLE": ((0.10, 0.40), (0.03, 0.16)),
         "CRUMPLED_PAPER": ((0.05, 0.25), (0.03, 0.16)),
         "ALUMINIUM_CAN":  ((0.06, 0.25), (0.03, 0.16)),
         "OBSTACLE":       ((0.20, 0.80), (0.15, 1.20))}


def pixel_class(r, g, b):
    mx = r if r > g else g
    if b > mx:
        mx = b
    if mx < VISION_MIN_V:
        return BG
    mn = r if r < g else g
    if b < mn:
        mn = b
    d = mx - mn
    sat = d / mx
    if sat < VISION_NEUTRAL_SAT:
        return NEUTRAL if mx >= 60 else BG
    if sat < VISION_COLOUR_SAT:
        return BG
    if mx == r:
        h = 60.0 * ((g - b) / d)
        if h < 0:
            h += 360.0
    elif mx == g:
        h = 60.0 * ((b - r) / d + 2.0)
    else:
        h = 60.0 * ((r - g) / d + 4.0)
    if 16.0 <= h <= 45.0:
        return ORANGE
    if h <= 9.0 or h >= 340.0:
        return RED
    if 195.0 <= h <= 250.0:
        return BLUE
    return BG


def paper_offset(alpha):
    """Horizontal distance from the floor point under the lowest visible edge of an ellipsoid
    (semi-axes a, a, c, resting on the floor) to its centre, for a ray with depression alpha."""
    s, c = math.sin(alpha), math.cos(alpha)
    x = (PAPER_C * c - math.sqrt(PAPER_A ** 2 * s * s + PAPER_C ** 2 * c * c)) / max(s, 1e-6)
    return -x


class CameraModel:
    """Intrinsics (from the device) + mounting on the robot (from config)."""

    def __init__(self, name, width, height, fov, mx, my, mz, yaw, pitch):
        self.name, self.W, self.H, self.fov = name, width, height, fov
        self.f = (width / 2.0) / math.tan(fov / 2.0)
        self.mx, self.my, self.mz, self.yaw, self.pitch = mx, my, mz, yaw, pitch
        self.cp, self.sp = math.cos(pitch), math.sin(pitch)

    def ray_world(self, uc, vc, heading, lat_sign=1):
        """World-frame direction of the ray through continuous image point (uc, vc)."""
        x, y, z = self.f, -lat_sign * (uc - self.W / 2.0), -(vc - self.H / 2.0)
        x, z = x * self.cp + z * self.sp, -x * self.sp + z * self.cp        # tilt down by `pitch`
        a = heading + self.yaw
        ca, sa = math.cos(a), math.sin(a)
        return (ca * x - sa * y, sa * x + ca * y, z)

    def position_world(self, pose, robot_z):
        x, y, h = pose
        c, s = math.cos(h), math.sin(h)
        return (x + c * self.mx - s * self.my, y + s * self.mx + c * self.my, robot_z + self.mz)


def find_blobs(img, W, H, stride):
    """Class map (sub-sampled by `stride`) -> list of blobs.
    A blob = dict(cls, cells[(gu, gv, brightness)])."""
    gw, gh = (W + stride - 1) // stride, (H + stride - 1) // stride
    cls = bytearray(gw * gh)
    bri = bytearray(gw * gh)
    rowbytes = 4 * W
    k = 0
    for gv in range(gh):
        base = gv * stride * rowbytes
        for gu in range(gw):
            i = base + 4 * gu * stride
            b, g, r = img[i], img[i + 1], img[i + 2]
            c = pixel_class(r, g, b)
            if c:
                cls[k] = c
                bri[k] = max(r, g, b)
            k += 1
    seen = bytearray(gw * gh)
    blobs = []
    for start in range(gw * gh):
        c = cls[start]
        if not c or seen[start]:
            continue
        stack, cells = [start], []
        seen[start] = 1
        while stack:
            p = stack.pop()
            gu, gv = p % gw, p // gw
            cells.append((gu, gv, bri[p]))
            for q in ((p - 1) if gu > 0 else -1, (p + 1) if gu < gw - 1 else -1,
                      (p - gw) if gv > 0 else -1, (p + gw) if gv < gh - 1 else -1):
                if q >= 0 and not seen[q] and cls[q] == c:
                    seen[q] = 1
                    stack.append(q)
        blobs.append(dict(cls=c, cells=cells))
    return blobs, gw, gh


def _refine_bottom(img, W, H, stride, umin, umax, vbot, c):
    """Find the true lowest pixel row of the blob at full resolution (coarse map skips rows)."""
    best = vbot
    for v in range(vbot + 1, min(H, vbot + stride)):
        row = v * 4 * W
        for u in range(max(0, umin), min(W, umax + 1)):
            i = row + 4 * u
            if pixel_class(img[i + 2], img[i + 1], img[i]) == c:
                best = v
                break
    return best


def detect(img, cam, pose, robot_z, stride=2, lat_sign=1, min_cells=4, debug=False):
    """All plausible detections in one image.  pose = (x, y, heading) of the robot centre.
    Returns a list of dict(label, xy, range, z_top, width, bright, cam, edge)."""
    if img is None:
        return []
    W, H = cam.W, cam.H
    blobs, gw, gh = find_blobs(img, W, H, stride)
    C = cam.position_world(pose, robot_z)
    out = []
    for bl in blobs:
        cells = bl["cells"]
        if len(cells) < min_cells:
            continue
        us = [c[0] for c in cells]
        vs = [c[1] for c in cells]
        umin, umax, vmin, vmax = min(us) * stride, max(us) * stride, min(vs) * stride, max(vs) * stride
        vbot = _refine_bottom(img, W, H, stride, umin, umax + stride - 1, vmax, bl["cls"]) if stride > 1 else vmax
        edge_bottom = vbot >= H - 1
        edge_side = umin <= 0 or umax + stride - 1 >= W - 1
        uc = (umin + umax + stride) / 2.0                     # horizontal centre of the blob
        d = cam.ray_world(uc, vbot + 1.0, pose[2], lat_sign)  # boundary object / floor
        if d[2] >= -1e-6:
            continue                                          # at or above the horizon: no floor point
        t = -C[2] / d[2]
        px, py = C[0] + t * d[0], C[1] + t * d[1]
        dh = math.hypot(d[0], d[1])
        ux, uy = d[0] / dh, d[1] / dh
        dist = t * dh                                         # camera -> front of the object (horizontal)
        dt = cam.ray_world(uc, float(vmin), pose[2], lat_sign)
        z_top = C[2] + dt[2] * (dist / max(math.hypot(dt[0], dt[1]), 1e-9))
        width = (umax - umin + stride) * dist / cam.f
        label = LABEL[bl["cls"]]
        br = sorted(c[2] for c in cells)
        bright = br[int(0.75 * (len(br) - 1))]
        if label == "CRUMPLED_PAPER":
            rad = paper_offset(math.atan2(-d[2], dh))
        else:
            rad = RADIUS[label]
        edge_top = vmin <= 0                                  # top cut off: real height is larger
        cx, cy = px + rad * ux, py + rad * uy
        rng = dist + rad
        if label == "OBSTACLE":
            # Known shape: axis-aligned box.  The lowest image point is its NEAREST corner/face;
            # use the column where the blob reaches the floor, then step half a side to the centre.
            ub = [c[0] for c in cells if c[1] == vmax // stride]
            ubc = (min(ub) + max(ub) + 1) * stride / 2.0 if ub else uc
            d2 = cam.ray_world(ubc, vbot + 1.0, pose[2], lat_sign)
            t2 = -C[2] / d2[2]
            qx, qy = C[0] + t2 * d2[0], C[1] + t2 * d2[1]
            vx, vy = qx - C[0], qy - C[1]
            nv = math.hypot(vx, vy)
            ax, ay = abs(vx) / nv, abs(vy) / nv
            h = RADIUS["OBSTACLE"]
            cx = qx + (math.copysign(h, vx) if ax > 0.38 else 0.0)
            cy = qy + (math.copysign(h, vy) if ay > 0.38 else 0.0)
            rng = nv
        why = None
        (hmin, hmax), (wmin, wmax) = SHAPE[label]
        if label != "OBSTACLE" and (edge_bottom or edge_side):
            why = "cut by image border"
        elif not ((hmin <= z_top <= hmax) or (edge_top and z_top > 0.05)):
            why = f"height {z_top:.2f} m implausible"
        elif not (wmin <= width <= wmax) and not (label == "OBSTACLE" and edge_side):
            why = f"width {width:.2f} m implausible"
        elif rng > VISION_MAX_RANGE:
            why = "too far"
        elif abs(cx) > 4.8 or abs(cy) > 4.8:
            why = "outside arena"
        elif any(abs(cx - bx) < BIN_HALF_OUTER + 0.15 and abs(cy - by) < BIN_HALF_OUTER + 0.15
                 for bx, by in BINS.values()):
            why = "bin"
        elif math.hypot(cx - pose[0], cy - pose[1]) < 0.40:
            why = "robot itself"
        if debug:
            print(f"    [{cam.name}] blob {label:14s} cells {len(cells):4d} u {umin}-{umax} v {vmin}-{vbot} "
                  f"-> ({cx:+.3f},{cy:+.3f}) range {rng:.2f} top {z_top:.2f} width {width:.2f} "
                  f"bright {bright} {'REJECT: ' + why if why else 'OK'}")
        if why:
            continue
        out.append(dict(label=label, xy=(cx, cy), range=rng, z_top=z_top, width=width,
                        bright=bright, cam=cam.name, edge=(edge_side or edge_bottom), cells=len(cells)))
    return out
