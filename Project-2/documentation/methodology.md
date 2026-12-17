# Methodology

## 1. Simulation set-up
* Webots R2025a, basic time step 32 ms, Python controller with Supervisor rights.
* Arena 10 m x 10 m (ENU, Z up). Waste: plastic bottle (-2, 0), crumpled paper (-1, 0), aluminium can (0, 1).
  Bins 0.65 m x 0.65 m, walls 0.22 m: plastic (3.5, -3.5), paper (2.5, -3.5), can (1.5, -3.5).
* Robot: KUKA YouBot - omnidirectional base with four mecanum wheels (r = 0.05 m), 5-joint arm, 2-finger gripper.
  Finger stroke patched to 0.07 m in `Youbot.proto` (the stock 0.025 m cannot open around an 8 cm bottle).
* World corrections, each needed for a physically correct task: bins got collision shapes; floor of the bins thin
  (top at 0.02 m) and walls 0.22 m (the arm cannot lift higher); waste masses 0.05 / 0.03 / 0.02 kg; paper collision
  shape = cylinder r 0.04 m, h 0.11 m; waste meshes rotated upright and scaled to match their collision cylinders
  (the OBJ files are Y-up, so before the fix they were lying on their side and floating).
* Recorded runs: `worlds/waste_sorting_world.wbt` with the simulated camera sensor (Section 2.4). Sections 2.1-2.3
  describe the real-image pipeline (`vision.py`), implemented and tested offline; worlds with camera devices would
  not open on the development PC.

## 2. Perception (camera)

### 2.1 Cameras
| Camera | Position on robot (x, y, z) | Yaw | Tilt down | Resolution | FOV |
|---|---|---|---|---|---|
| cam_front | (0.30, 0.00, 0.15) m | 0 deg | 28.6 deg | 256 x 192 | 1.2 rad (69 deg) |
| cam_left | (0.24, 0.14, 0.15) m | 60 deg | 28.6 deg | 256 x 192 | 1.2 rad |

The front camera is used for search and grasping. The left camera covers the direction of travel to the bins while
the robot drives sideways (the robot keeps facing -Y during transport). Together they see from -34 deg to +94 deg.

### 2.2 Image processing (`vision.py`)
1. **Colour segmentation.** For every pixel: brightness V = max(R,G,B), saturation S = (max-min)/max, hue H.
   * S < 0.20 and V >= 60 -> WHITE (paper)
   * S > 0.45: 16 deg <= H <= 45 deg -> ORANGE (obstacle); H <= 9 deg or H >= 340 deg -> RED (can);
     195 deg <= H <= 250 deg -> BLUE (bottle)
   * everything else (green floor, walls, sky, green/yellow bins) is background.
2. **Connected components** (4-neighbour flood fill) on a 2x sub-sampled class map -> blobs; the lowest row is then
   refined at full resolution.
3. **Monocular ground-plane ranging.** With focal length f = (W/2)/tan(FOV/2), the ray through image point (u, v) in
   the camera frame is d_c = (f, -(u - W/2), -(v - H/2)). It is tilted by the camera pitch, rotated by the camera yaw
   plus the robot heading, and intersected with the floor z = 0:
   `t = -z_cam / d_z`, `P = C + t * d`. The ray uses the blob's lowest row (where the object touches the floor) and its
   middle column.
4. **Object centre.** For upright cylinders, centre = P + r * (horizontal ray direction) with the known radius r.
   For the rounded paper wad (ellipsoid with semi-axes a = 0.04 m, c = 0.055 m) the exact offset for a ray with
   depression angle alpha is `x = (c cos(alpha) - sqrt(a^2 sin^2(alpha) + c^2 cos^2(alpha))) / sin(alpha)`.
   For the 0.5 m obstacle boxes (known axis-aligned) the centre is half a side beyond the nearest corner.
5. **Sanity filters.** The visible height (from the blob's top row) and width must fit the class. Blobs are rejected if
   cut by the image border, outside the arena, inside a bin footprint, under the robot or further than 4.5 m.
6. **Calibration check.** During the first look-around the left/right image sign is compared once against the known
   initial waste positions, and the better one is kept. This is like an extrinsic check with landmarks.

### 2.3 Use of the detections
* Look-around (8 stops x 50 deg): estimates of all waste -> class -> target bin, A* cost -> visiting order.
* The A* occupancy grid contains the waste where the camera has seen it.
* Before grasping: robot stands still, front camera at full resolution, 3 frames averaged. The estimate is used as the
  grasp target if it agrees with the localisation within `PICK_CAMERA_TOL` = 8 mm (the grasp tolerance is about
  +-5 mm). Otherwise the Supervisor position is used, and this is counted in the PERCEPTION REPORT.
* Case 3: every 4 control steps (128 ms) both cameras look for orange obstacles within 2.6 m. An obstacle is added to
  the map when first seen. A later, closer view that is not cut by the image border corrects its position.
### 2.4 Simulated camera sensor (used for the recorded runs)
* 4-camera ring on the robot, FOV 109 deg each, range 6 m. An object is detected when it is inside a camera's field
  of view and range; its position gets Gaussian noise of 2 mm + 6 mm per metre of distance. Colour classes: blue =
  plastic, white = paper, grey = can, orange = obstacle. Used automatically when the world has no camera devices.

## 3. Path planning - A*
* Occupancy grid 100 x 100 cells of 0.1 m. Blocked: arena border, bins, detected waste and obstacles, each inflated by
  robot radius + 0.05 m safety margin. Robot radius 0.30 m without load. While carrying it is 0.58 m, because the
  object is held out in front; if no path exists, the radius steps down to 0.50, 0.42 and 0.35 m.
* 8-connected moves (cost 1 and sqrt(2)), no corner cutting, Euclidean heuristic h = sqrt(dr^2 + dc^2), which is
  admissible, so A* returns the shortest grid path.
* Pick pose: 36 candidate points on a circle of radius 0.536 m around the object; the one with the shortest A* path is
  chosen. In the carry experiments it is chosen relative to the bin side, so it does not depend on how the previous
  leg ended.
* Collinear cells are merged (`simplify`) into a polyline. A trapezoidal speed profile (0.2 m/s, 0.25 m/s^2) along the
  polyline is the reference trajectory r(t).
* Re-planning (case 3): when a detected obstacle lies within the robot clearance of the remaining reference path, the
  robot stops briefly, runs A* again from its current measured pose, and continues on the new reference. The cells
  within 0.45 m of the robot are freed, so it can leave a tight spot. A 3 s guard prevents re-plan thrashing.

## 4. Control - PID
* Position control in the world frame, separately for x and y:
  `v = v_ref + sat( Kp e + Ki integral(e) dt + Kd de/dt , +-0.15 m/s )`, with e = r(t) - measured position,
  Kp = 0.8, Ki = 0.02, Kd = 0.08. The derivative is low-pass filtered (the measurement is noisy).
* Heading control: `omega = Kp_h e_th + Ki_h integral(e_th) + Kd_h de_th/dt`, (2.0, 0.05, 0.1), saturated.
* World velocity is rotated into the body frame with the measured heading:
  `vbx = cos(th) vx + sin(th) vy`, `vby = -sin(th) vx + cos(th) vy`.
* Mecanum wheel mapping: w = [vx+vy, vx-vy, vx-vy, vx+vy]/r + rotation pattern [1,-1,1,-1].
  The rotation sign is measured automatically at start-up.
* Open loop (cases 1 and 2): the same reference velocity, rotated with the planned heading, no correction.

## 5. Ideal and non-ideal modelling
| | Case 1 IDEAL | Case 2 NON_IDEAL_NO_PID | Case 3 NON_IDEAL_WITH_PID |
|---|---|---|---|
| Wheel slip | none | yes | identical to case 2 |
| Pose sensor noise | none | yes | identical to case 2 |
| Unexpected obstacles | none | 1-2 boxes 0.5 m | identical to case 2 |
| Feedback | none | none | PID position + heading |
| Camera obstacle detection + re-planning | no | no | yes |

* **Wheel slip** (kinematic model): `w_eff,i = w_cmd,i (1 - s_i(t))`, with `s_i(t) = clip(0.05 + b_i + n_i(t), 0, 0.25)`.
  b_i ~ N(0, 0.02) is a constant per-wheel bias; unequal wheels make the robot curve. n_i is an Ornstein-Uhlenbeck
  process (sigma 0.01, tau 1 s), i.e. slowly varying slip.
* **Sensor noise:** measured pose = true pose + N(0, 0.02 m) in x and y, + N(0, 0.01 rad) in heading.
* **Unexpected obstacles:** created at run time (they are not on the robot's map). One is exactly ON the nominal route
  at 45 % of its length; a second is 0.65 m beside it at 70 %, if there is room. The nominal route starts from the
  object's known initial position, so the obstacles are identical in cases 2 and 3.
* **Fairness:** same random seed (42), same start, same first plan, same time step and same obstacles; the only
  difference between cases 2 and 3 is the control.

## 6. Kinematics of the arm
* arm1 yaws about Z. arm2, arm3 and arm4 are parallel pitch joints (axis 0, -1, 0), so after arm1 the arm moves in one
  vertical plane. arm5 is the wrist roll (kept 0).
* **Forward kinematics** in the arm plane (r = distance from the arm axis, z = height). The tilt angles from vertical
  are a1 = -t2, a2 = -(t2+t3), a3 = -(t2+t3+t4). Starting from J2 = (0.033, 0.147):
  `J3 = J2 + L2 (sin a1, cos a1)`, `J4 = J3 + L3 (sin a2, cos a2)`, `W = J4 + L4 (sin a3, cos a3)`,
  `G = W + depth (sin a3, cos a3)`. L2 = 0.155, L3 = 0.135, L4 = 0.081 m. Robot frame:
  `x = 0.156 + r cos t1`, `y = r sin t1`.
* **Inverse kinematics** (analytic): t1 = atan2(y, x - 0.156). For a chosen tool pitch, J4 = G - (L4 + depth) u.
  The law of cosines on the triangle J2-J3-J4 gives two elbow branches. Solutions are filtered by the joint limits and
  a floor/body clearance screen; the one with the largest limit margin is chosen. The check FK(IK(G)) = G gives an
  error of 0.00 mm.
* Cartesian straight lines (approach, lift, release) are interpolated in 1.5 cm steps, choosing the branch closest to
  the previous joint vector.

## 7. Pick, carry, place
1. Open the gripper to object width + 2 x 12 mm. arm1 yaws while the arm is vertical. Pre-grasp pose, then a straight
   approach along the tool axis.
2. Check the gripper-object distance; if the object was pushed, do not close on air (retry).
3. Close the gripper to object width - 2 x 6 mm. The fingers stall on the object: "stalled" = measured width larger
   than the empty-close width and close to the object width.
4. Lift 12 cm. Lift test: the object rose more than 7 cm AND stays within 6 cm of the FK gripper point.
5. Carry pose: the object's bottom is above the wall height. Drive / track to the dock point (0.655 m from the bin centre).
6. Release: measure the object's offset from the gripper and aim the object (not the gripper) at the bin centre.
   Open, then leave diagonally up and back (a flat retreat drags the object over the wall). Finally check that the
   object rests inside the bin.

## 8. Data and metrics
Logged every 32 ms per object: time, actual / measured / planned x, y, heading, position error, heading error, distance
travelled, collisions, re-plans, re-plan time, clearance to obstacles, optimal length, status, sorting result.
Metrics (`data_logger.py`): mean, RMSE and max position error; mean and max heading error; mean cross-track error;
final error; execution time; time to goal; distance; path efficiency = optimal length / distance; collisions (events
of the 0.30 m robot circle touching waste, bins, obstacles or walls); re-plans; minimum clearance; completion
(final error <= 0.10 m); sorting result (object resting inside the correct bin).
