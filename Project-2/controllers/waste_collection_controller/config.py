"""
config.py  -  all constants in one place.
Geometry numbers come directly from protos/Youbot.proto (R2025a).
"""
import math
import os

# ------------------------------------------------------------------
# WHAT TO RUN
# ------------------------------------------------------------------
# Order in which the robot handles the waste.
SEQUENCE = ["PLASTIC_BOTTLE", "CRUMPLED_PAPER", "ALUMINIUM_CAN"]

# ------------------------------------------------------------------
# YOUBOT ARM GEOMETRY  (from Youbot.proto)
# ------------------------------------------------------------------
ARM_BASE_X = 0.156          # arm mount, in robot frame (x forward)
J2_R = 0.033                # joint-2 offset from arm axis (radial)
J2_Z = 0.077 + 0.07         # joint-2 height above robot origin
L2 = 0.155                  # joint2 -> joint3
L3 = 0.135                  # joint3 -> joint4
L4 = 0.081                  # joint4 -> joint5 (wrist origin)

# (min, max) for arm1..arm5
JOINT_LIMITS = [
    (-2.9496, 2.9496),
    (-1.13446, 1.5708),
    (-2.63545, 2.54818),
    (-1.78024, 1.78024),
    (-2.92343, 2.92343),
]
ARM_HOME = [0.0, 0.0, 0.0, 0.0, 0.0]

# Gripper (finger plates).  Gap between the two finger tip plates is
# FINGER_PAD_GAP + s_left + s_right   (s = slider position, metres).
FINGER_PAD_GAP = 0.021
FINGER_MAX = 0.07           # needs the patched Youbot.proto (was 0.025)
GRIP_FORCE = 40.0           # N per finger while holding
FINGER_SPEED = 0.03         # m/s
SQUEEZE = 0.006             # close this much tighter than the object (per side)
OPEN_CLEARANCE = 0.012      # clearance per side when open

# ------------------------------------------------------------------
# ARM MOTION
# ------------------------------------------------------------------
ARM_MAX_SPEED = 0.6         # rad/s  (hardware max is 1.5708)
ARM_TOLERANCE = 0.02        # rad  - a joint counts as "arrived" inside this
APPROACH_DISTANCE = 0.12    # m  back-off along the tool axis for pre-grasp
LIFT_HEIGHT = 0.12          # m
CART_STEP = 0.015           # m per Cartesian interpolation step

# ------------------------------------------------------------------
# OBJECTS
#   pitch: tool angle measured from straight-up, towards forward.
#          90 deg = horizontal, 180 deg = pointing straight down.
#   depth: distance from wrist (joint 5) to the grasp point G
#   dz   : G is this far ABOVE the object centre
#   r_des: distance from ARM AXIS to the object when grasping
#   carry_r: arm radial reach while driving (smaller = safer)
# ------------------------------------------------------------------
D2R = math.pi / 180.0
# All three objects are gripped close to their centre of mass (small dz) so
# gravity does not twist them around the finger pads while driving.
OBJECTS = {
    "PLASTIC_BOTTLE": dict(
        bin="PLASTIC_BIN", diameter=0.08, half_height=0.12,
        pitches=[105 * D2R, 100 * D2R, 110 * D2R], depth=0.132, dz=0.02,
        r_des=0.38, carry_r=0.32, release_r=0.38, release_z=0.40, carry_pitch=100 * D2R),
    "ALUMINIUM_CAN": dict(
        bin="CAN_BIN", diameter=0.07, half_height=0.07,
        pitches=[120 * D2R, 115 * D2R, 125 * D2R, 130 * D2R], depth=0.121, dz=0.045,
        r_des=0.38, carry_r=0.32, release_r=0.38, release_z=0.38, carry_pitch=112 * D2R),
    "CRUMPLED_PAPER": dict(          # collision proxy = cylinder 8 cm wide x 11 cm tall (same grip as the can)
        bin="PAPER_BIN", diameter=0.08, half_height=0.055,
        pitches=[125 * D2R, 120 * D2R, 130 * D2R], depth=0.130, dz=0.03,
        r_des=0.38, carry_r=0.32, release_r=0.38, release_z=0.36, carry_pitch=112 * D2R),
}

# ------------------------------------------------------------------
# BINS  (patched world: walls 0.22 m high, floor top at 0.02 m)
# ------------------------------------------------------------------
BINS = {
    "PLASTIC_BIN": (3.5, -3.5),
    "PAPER_BIN":   (2.5, -3.5),
    "CAN_BIN":     (1.5, -3.5),
}
BIN_HALF_OUTER = 0.325
BIN_HALF_INNER = 0.245
BIN_WALL_TOP = 0.22
BIN_AIM = 0.10              # aim the OBJECT this far from bin centre, towards the robot
BIN_FLOOR_TOP = 0.02
DOCK_DISTANCE = 0.655       # robot centre -> bin centre when docked
PRE_DOCK_DISTANCE = 1.10    # robot centre -> bin centre before docking

# ------------------------------------------------------------------
# NAVIGATION  (your existing, working values are kept)
# ------------------------------------------------------------------
KP, KI, KD = 0.8, 0.02, 0.08
MAX_WHEEL_SPEED = 2.4
MAX_LINEAR_SPEED = 0.25
METRES_PER_SECOND_PER_RAD = 0.05
WAYPOINT_TOLERANCE = 0.07
FINAL_POSITION_TOLERANCE = 0.05
INTEGRAL_LIMIT = 0.5
WAYPOINT_ITER_LIMIT = 2500

HEADING_HOLD = True
HEADING_HOLD_KP = 1.0
HEADING_HOLD_MAX = 0.3

ROTATION_TOLERANCE = math.radians(1.0)
ROTATION_KP = 2.0
MAX_ROTATION_SPEED = 1.0
MIN_ROTATION_SPEED = 0.12
ROTATION_TIMEOUT = 1500

WORLD_MIN, WORLD_MAX = -5.0, 5.0
CELL_SIZE = 0.10
GRID_SIZE = int(round((WORLD_MAX - WORLD_MIN) / CELL_SIZE))
ROBOT_RADIUS = 0.30         # robot only
CARRY_RADIUS = 0.58         # robot + object held out in front
SAFETY_MARGIN = 0.05

WASTE_RADII = {"PLASTIC_BOTTLE": 0.04, "CRUMPLED_PAPER": 0.04, "ALUMINIUM_CAN": 0.035}


# ==================================================================
# EXPERIMENT MODE  (the three required test cases)
# ==================================================================
# RUN_MODE = "DEMO"        -> FINAL INTEGRATED DEMO: look with the camera, classify, plan, pick, carry, sort
#                             (records videos/final_demo.mp4)
# RUN_MODE = "EXPERIMENT"  -> navigation experiment on an empty route, selected by TEST_MODE
# RUN_MODE = "CARRY_EXPERIMENT" -> the SAME three test cases, but while the robot picks up the
#                                  carries EACH object to its bin (full task) - the 3 recorded cases
RUN_MODE = "DEMO"
TEST_MODE = "IDEAL"        # "IDEAL" | "NON_IDEAL_NO_PID" | "NON_IDEAL_WITH_PID"

_HERE = os.path.dirname(os.path.abspath(__file__))
RESULTS_DIR = os.path.abspath(os.path.join(_HERE, "..", "..", "results"))
VIDEOS_DIR = os.path.abspath(os.path.join(_HERE, "..", "..", "videos"))

EXPERIMENT_SEED = 42                 # same seed -> identical disturbances
EXP_START = (-3.5, 0.0)              # identical start pose for all three tests
EXP_START_HEADING = 0.0
EXP_GOAL = (3.5, -2.4)               # in front of the plastic bin
EXP_V_REF = 0.20                     # m/s   reference speed along the A* path
EXP_ACCEL = 0.25                     # m/s^2 speed ramp up / down
EXP_SETTLE_S = 5.0                   # extra time to let the robot settle at the end
EXP_GOAL_TOL = 0.10                  # m     "navigation completed" if final error <= this
EXP_MAX_WHEEL_SPEED = 10.0           # rad/s (motor limit is 14.8)

# Disturbance model (see disturbance_models.py for the reasoning)
SLIP_MEAN = 0.05                     # average 5 % loss of wheel speed
SLIP_BIAS_SIGMA = 0.02               # per-wheel constant difference (std dev)
SLIP_OU_SIGMA = 0.01                 # time-varying part (std dev)
SLIP_TAU = 1.0                       # s, correlation time of the time-varying part
SLIP_MAX = 0.25
NOISE_POS_SIGMA = 0.02               # m   position measurement noise (std dev)
NOISE_HEADING_SIGMA = 0.01           # rad heading measurement noise (std dev)

# Feedback gains.  Position PID = your existing KP/KI/KD.
HEAD_KP, HEAD_KI, HEAD_KD = 2.0, 0.05, 0.1
PID_MAX_CORRECTION = 0.15            # m/s limit on the PID correction

RECORD_VIDEO = True                  # Webots saves the .mp4 for you
VIDEO_WIDTH, VIDEO_HEIGHT = 1280, 720
VIDEO_SPEEDUP = 2                    # movie plays 2x faster than simulation time
VIDEO_QUALITY = 90                   # 1..100 (100 is slow to encode)
VIDEO_EXTRA_WAIT_S = 15              # extra wall-clock seconds of waiting after Webots says the movie is ready
DEMO_VIDEO_NAME = "final_demo.mp4"
DRAW_MARKERS = True                  # green = planned path, coloured dots = actual path


# ==================================================================
# OBSTACLES + CARRY TEST OBJECTS
# ==================================================================
# Static boxes standing in the arena (x, y, half-size in metres).  They are
# created in the world file AND known to the A* planner / collision counter.
OBSTACLES = []                       # permanent known obstacles (none: unexpected ones appear at run time)
# Objects handled one after another in a CARRY_EXPERIMENT run
CARRY_OBJECTS = ["PLASTIC_BOTTLE", "CRUMPLED_PAPER", "ALUMINIUM_CAN"]


# ==================================================================
# PERCEPTION (cameras) + UNEXPECTED OBSTACLES
# ==================================================================
PERCEPTION_ENABLED = True            # robot finds and classifies waste with its cameras
# SIMULATED 4-camera ring (only used by the simulated sensor model): (name, x, y, yaw) in the robot frame
CAMERAS = [("cam_front", 0.30, 0.0, 0.0),
           ("cam_left", 0.0, 0.22, math.pi / 2),
           ("cam_back", -0.30, 0.0, math.pi),
           ("cam_right", 0.0, -0.22, -math.pi / 2)]
# colour labels of the simulated sensor (same classes as the real image classifier in vision.py)
CLASS_COLOURS = {"PLASTIC_BOTTLE": (0.0, 0.3, 1.0),
                 "CRUMPLED_PAPER": (1.0, 1.0, 1.0),
                 "ALUMINIUM_CAN": (0.5, 0.5, 0.5),
                 "OBSTACLE": (1.0, 0.5, 0.0)}
PERCEPTION_MAX_ERROR = 0.05          # m: camera estimate vs ground truth accepted below this
PERCEPTION_STRICT = False            # True = never fall back to the Supervisor position
SENSE_RANGE = 3.0                    # m: obstacles further away are ignored
OBSTACLE_SIZE = 0.5                  # m: side of the unexpected box obstacles

# Where detections come from:
#   "AUTO"      = REAL Webots cameras + image processing (vision.py) if the world has them,
#                 otherwise the simulated camera sensor.  (DEFAULT - works with every world)
#   "CAMERA"    = real cameras only
#   "SIMULATED" = always the simulated 4-camera sensor model (used for the first result set)
PERCEPTION_SOURCE = "AUTO"

# REAL cameras mounted on the YouBot (bodySlot) - MUST match worlds/waste_sorting_world_camera.wbt
# (name, x, y, z in the robot frame [m], yaw [rad, + = to the left], pitch [rad, + = tilted down])
REAL_CAMERAS = [("cam_front", 0.30, 0.00, 0.15, 0.00, 0.50),
                ("cam_left",  0.24, 0.14, 0.15, 1.05, 0.50)]
CAMERA_PERIOD_MS = 64                # cameras render every 2 basic time steps
CAMERA_SENSE_EVERY = 4               # case 3: look for obstacles every 4 control steps (128 ms)
CAMERA_STRIDE = 2                    # image sub-sampling for searching (refine uses full resolution)
OBSTACLE_SENSE_RANGE = 2.6           # m: camera obstacle detections further away are not trusted yet
SWEEP_BEFORE_LEG = False             # True = turn on the spot to look before each carry leg
                                     # (done automatically when only the front camera exists)
PICK_CAMERA_TOL = 0.008              # m: grasp target from the camera is used if it agrees with the
                                     # Supervisor localisation within this (grasp tolerance is ~5 mm)
VISION_DEBUG = False                 # True = print every blob the cameras see (for tuning)
# colour thresholds of vision.py (tested on the camera_test picture from your PC)
VISION_NEUTRAL_SAT = 0.20            # saturation below this = white (paper)
VISION_COLOUR_SAT = 0.45             # saturation above this = a real colour (blue bottle, red can, orange box)
VISION_MIN_V = 45                    # darker pixels are ignored (deep shadow)
VISION_MAX_RANGE = 4.5               # m

SIM_CAMERA_FOV = 1.9                 # rad, per camera of the simulated 4-camera ring
SIM_CAMERA_RANGE = 6.0               # m
SIM_CAMERA_NOISE = 0.002             # m, constant part of the position noise of simulated detections
SIM_CAMERA_NOISE_PER_M = 0.006       # m per metre of range (far objects are less accurate)

SWEEP_STOPS = 8                      # look-around: number of stops for a full turn
SWEEP_SPEED = 2.5                    # wheel rad/s while turning to look (normal rotation uses <= 1.0)
