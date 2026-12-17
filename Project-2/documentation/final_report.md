# Autonomous Mobile Manipulator for Intelligent Waste Collection and Sorting in a 3D Simulation Environment using Webots

B.Tech Computer Science - AI and Robotics project - Webots R2025a, Python

---

## 1. Abstract
This project builds a complete autonomous waste-sorting robot in simulation. A KUKA YouBot mobile manipulator
detects waste with an on-board camera sensor, classifies it by colour (plastic bottle, aluminium can, crumpled paper), plans
a collision-free route with A* on an occupancy grid, navigates with PID control, grasps the object with analytic inverse
kinematics, carries it and drops it into the matching bin. The robot was evaluated on the full task under three
conditions: (1) ideal, with path planning only; (2) non-ideal (wheel slip, sensor noise, unexpected obstacles on the
route) without feedback; and (3) the same non-ideal conditions with PID feedback, camera obstacle detection and A*
re-planning. In the recorded runs the ideal case sorted 3/3 objects with a mean tracking error of 0.55 cm. The
non-ideal case without control collided in every leg and sorted 0/3, with a mean error of 64.6 cm. With control and
re-planning the robot sorted 3/3, with 1.00 cm mean error, 0 collisions and only 3-5 % extra path length.

## 2. Introduction
Waste sorting at the source is repetitive, dirty and sometimes unsafe work. Mobile manipulators - a mobile base plus a
robot arm - can collect scattered items and sort them into separate streams. Such a robot needs four abilities:
perception (what and where is the waste), planning (how to get there without collisions), control (how to follow the
plan when wheels slip and sensors are noisy) and manipulation (how to pick and place an object). This project
integrates all four in Webots, a physics-based robot simulator. It also studies quantitatively how much feedback
control and re-planning matter when the world is not ideal.

## 3. Problem statement
Design and simulate a mobile manipulator that autonomously (a) finds and classifies waste objects with a camera,
(b) computes its own collision-free route, (c) navigates to each object, (d) picks it up, (e) carries it to the correct
bin and releases it inside, and (f) repeats for all objects. Then compare ideal and non-ideal movement and show what
feedback control and re-planning improve.

## 4. Objectives
1. Build a 3D arena with three waste types and three colour-coded bins.
2. Implement camera-based detection and colour classification of the waste.
3. Implement A* path planning on an occupancy grid with robot-size inflation.
4. Implement PID trajectory tracking for the omnidirectional base.
5. Implement forward and inverse kinematics of the 5-DOF arm and a verified grasp (finger stall + lift test).
6. Implement transport and release with an inside-bin check.
7. Model wheel slip, sensor noise and unexpected obstacles; run three test cases under fair conditions.
8. Log data, compute metrics (mean / RMSE / max error, heading error, time, distance, collisions, completion) and
   plot graphs from the real data.
9. Record a video of each case and a final integrated demo.

## 5. Existing system and proposed system
**Existing approaches.** Typical student or tutorial robots in Webots either teleport objects into bins, follow
hand-coded waypoints, or use a fixed plan computed once. Waste "detection" is often read directly from the simulator,
and disturbances are ignored, so the results say nothing about robustness.

**Proposed system.**
* Perception with a camera sensor model (field of view, range, noise that grows with distance) and colour
  classification. A real image-processing pipeline (colour segmentation + monocular ground-plane ranging,
  `vision.py`) is also implemented and tested offline.
* The robot plans everything itself: visiting order by A* cost, pick pose by A* over 36 candidates, transport path to
  the correct bin.
* Real physical grasping: no teleporting. A grasp counts only when the fingers stall on the object and a lift test
  confirms it.
* Explicit ideal / non-ideal modelling with a fair comparison (same seed, same start, same first plan, same obstacles).
* Closed-loop recovery: PID on the measured pose, plus camera-triggered A* re-planning.

## 6. Robot and tools
| Item | Details |
|---|---|
| Robot | KUKA YouBot: omnidirectional base with 4 mecanum wheels (radius 0.05 m), 5-joint arm, 2-finger gripper (finger stroke patched 0.025 -> 0.07 m) |
| Arm geometry | arm1 yaw at x = 0.156 m; parallel pitch joints arm2-arm4; link lengths 0.155 / 0.135 / 0.081 m; wrist roll arm5 |
| Perception | simulated 4-camera sensor ring (FOV 109 deg each, range 6 m, noise 2 mm + 6 mm per metre); real-image pipeline in `vision.py` |
| Simulator | Webots R2025a, ODE physics, 32 ms time step, Supervisor API |
| Language | Python 3 (controller, no external libraries); Matplotlib for the graphs |
| OS / editor | Windows 11, VS Code |

## 7. System architecture
The controller is modular (`controllers/waste_collection_controller/`):

| Module | Responsibility |
|---|---|
| `waste_collection_controller.py` | mission logic: look, plan order, pick, carry, place; modes DEMO / CARRY_EXPERIMENT / EXPERIMENT |
| `vision.py` | image processing: colour classes, blobs, ground-plane ranging, filters |
| `perception.py` | cameras (real or simulated), look-around, close-range refine, obstacle detections |
| `navigation.py` | wheel mapping, rotation, PID waypoint driving, occupancy grid + A* |
| `arm_kinematics.py` | FK, analytic IK (two elbow branches), limits, clearance screen, Cartesian paths |
| `manipulation.py` | arm/gripper control, pick with verification, carry pose, release with inside-bin check |
| `experiments.py` | reference trajectory, the three test cases, slip/noise injection, obstacles, re-planning, video |
| `disturbance_models.py` | seeded wheel-slip and sensor-noise models |
| `data_logger.py` | CSV logging and metrics |
| `config.py` | every constant and switch |

Data flow: camera sensor (`perception`, or `vision` for real images) -> (world positions + class) -> planner grid / visiting order / grasp
target -> `navigation` (A* + PID) and `manipulation` (IK) -> wheels and joints. `experiments` wraps the transport leg
with disturbances and logging.

## 8. Flowchart
The complete flowchart of the implemented system is in `documentation/project_flowchart.md` (Mermaid). Summary:
initialise -> look around with the cameras -> classify -> choose order -> A* to the pick pose -> PID drive -> camera
close-up -> IK grasp -> lift test (retry if needed) -> carry pose -> A* to the bin -> track (case 1 / 2 / 3; in case 3
camera + re-plan) -> dock -> release -> inside-bin check -> next object -> save CSV -> graphs.

## 9. A* path planning
The arena is discretised into a 100 x 100 grid of 0.1 m cells. A cell is blocked if it lies within robot radius +
0.05 m of the arena border, a bin, a detected waste item or a detected obstacle (robot radius 0.30 m, or 0.58 m while
carrying, because the object is held in front). A* expands nodes in order of f = g + h, where g is the path cost so far
(1 per straight move, sqrt(2) per diagonal move) and h is the Euclidean distance to the goal. h never overestimates, so
A* returns the shortest path on the grid. Diagonal moves that would cut the corner of a blocked cell are forbidden. The
cell path is reduced to its corner points and executed as a polyline with a trapezoidal speed profile (0.2 m/s,
0.25 m/s^2). Planning took 44-136 ms per re-plan in the experiments.

## 10. PID control
For each axis the controller adds a feedback correction to the reference velocity of the planned trajectory:
`v(t) = v_ref(t) + Kp e(t) + Ki integral(e) dt + Kd de/dt`, with e = planned position - measured position,
Kp = 0.8, Ki = 0.02, Kd = 0.08. The correction is limited to +-0.15 m/s and the derivative is low-pass filtered against
measurement noise. A separate heading PID (2.0, 0.05, 0.1) holds the planned orientation. The world-frame command is
rotated into the robot frame with the measured heading and mapped to the four mecanum wheels. The integral term
removes the steady error caused by the constant part of the wheel slip. The proportional term reacts to the varying
part.

## 11. Ideal and non-ideal modelling
| | Case 1 Ideal | Case 2 Non-ideal, no control | Case 3 Non-ideal, with control |
|---|---|---|---|
| Wheel slip / sensor noise | no | yes | yes (identical) |
| Unexpected obstacles | no | yes | yes (identical) |
| Feedback (PID) | no | no | yes |
| Camera obstacle detection + A* re-planning | no | no | yes |

The non-ideal obstacles are 0.5 m boxes created at run time, so they are not on the robot's map. One stands on the
nominal route at 45 % of its length; a second stands 0.65 m beside the route at 70 %, when there is room.

## 12. Wheel slip and sensor noise
* Effective wheel speed `w_eff = w_cmd (1 - s_i(t))` with `s_i = clip(0.05 + b_i + n_i(t), 0, 0.25)`. b_i ~ N(0, 0.02)
  is a fixed per-wheel bias (wear, uneven load) that makes the robot curve. n_i(t) is an Ornstein-Uhlenbeck process
  (sigma 0.01, correlation time 1 s), i.e. smoothly varying slip.
* Measured pose = true pose + N(0, 0.02 m) per axis, heading + N(0, 0.01 rad).
* All random numbers come from generators seeded with 42, and each control step draws the same number of values, so
  cases 2 and 3 receive exactly the same disturbance sequence.

## 13. Forward and inverse kinematics
Because arm2, arm3 and arm4 are parallel, the arm works in one vertical plane after the yaw arm1.
**FK:** with tilt angles a1 = -t2, a2 = -(t2+t3), a3 = -(t2+t3+t4),
J3 = J2 + L2(sin a1, cos a1), J4 = J3 + L3(sin a2, cos a2), W = J4 + L4(sin a3, cos a3), and the grasp point
G = W + d(sin a3, cos a3), where d is the grasp depth. In the robot frame: x = 0.156 + r cos t1, y = r sin t1.
**IK:** t1 = atan2(y, x - 0.156). For a chosen tool pitch the wrist point J4 follows directly. The law of cosines on
the triangle J2-J3-J4 gives t2 and t3 (elbow up / down), and t4 = a2 - pitch. Solutions are checked against the joint
limits and a floor / body clearance screen; the solution with the largest limit margin is chosen. Several tool pitches
are tried in order (bottle 105 deg, can 120 deg, paper 125 deg). The verification FK(IK(G)) gave 0.00 mm error for
every grasp.

## 14. Arm and gripper
The arm moves all joints together so that they arrive at the same time, and a move succeeds only when every joint
sensor is within 0.02 rad of its target. Approach, lift and release follow straight Cartesian lines interpolated every
1.5 cm. Gripper gap = 0.021 + s_left + s_right. The fingers open to object width + 24 mm and close to object width -
12 mm with 40 N per finger, so they stall on the object. A "stall" is detected from the finger sensors.

## 15. Pickup and sorting
1. Pick pose 0.536 m from the object, robot facing it. Close-range camera look at full resolution.
2. IK grasp: pre-grasp, straight approach, check that the object was not pushed, close, lift 12 cm.
3. Lift test: the object rose more than 7 cm and stays within 6 cm of the FK gripper point. Otherwise open, retreat,
   look again and retry (up to 3 navigation attempts x 2 grasp attempts).
4. Carry pose: the object's bottom is above the bin wall (0.22 m) with a margin.
5. Dock 0.655 m in front of the correct bin, using the measured pose.
6. Release: the real offset of the object in the gripper is measured, and the object (not the gripper) is aimed at the
   bin centre. Open, leave diagonally up and back, arm home.
7. Inside-bin check after the arm has left: the object must rest inside the bin's inner walls.

## 16. Experimental setup
* World: `worlds/waste_sorting_world.wbt`. Time step 32 ms, seed 42, reference speed 0.2 m/s, accelerations 0.25 m/s^2.
* Each run (`RUN_MODE = "CARRY_EXPERIMENT"`) handles all three objects. For each object: look -> pick (same for all
  cases) -> tracked transport leg in the selected case -> release. The world is reloaded before every run.
* Completion = final error <= 0.10 m. Sorting result = object resting inside the correct bin.
* Detection used the simulated camera sensor (Section 20). The real-image pipeline was verified offline on
  ray-traced images and in a full mock run of the controller.
* Obstacles are identical in cases 2 and 3, with one exception: in case 2 the paper leg got only one obstacle,
  because the bottle that had just missed its bin was lying on the spot of the on-route obstacle (an obstacle is
  never placed on top of a waste item).

## 17. The three test cases
* **Video 1 - Ideal** (`videos/carry_video1_ideal.mp4`, 252 s): blue trail; the robot follows the green planned path
  exactly and sorts all three objects.
* **Video 2 - Non-ideal without PID** (`videos/carry_video2_nonideal_without_pid.mp4`, 205 s): red trail; the robot
  drifts away from the plan, drives into the orange obstacles and misses every bin.
* **Video 3 - Non-ideal with PID** (`videos/carry_video3_nonideal_with_pid.mp4`, 230 s): yellow trail; the camera sensor detects
  the obstacle, a magenta re-planned path appears, the robot drives around it and sorts all three objects.
* **Final integrated demo** (`videos/final_demo.mp4`, 272 s, `RUN_MODE = "DEMO"`): look -> classify -> plan -> pick -> carry
  -> sort for all objects.

## 18. Results and graphs
| Object | Case | Mean err (cm) | RMSE (cm) | Max err (cm) | Max hdg err (deg) | Final err (cm) | Time to goal (s) | Distance (m) | Collisions | Re-plans | Result |
|---|---|---|---|---|---|---|---|---|---|---|---|
| bottle | 1 | 1.07 | 1.14 | 1.62 | 0.00 | 1.61 | 34.0 | 6.82 | 0 | 0 | INSIDE_BIN |
| bottle | 2 | 150.56 | 205.31 | 347.23 | 4.38 | 347.22 | - | 3.12 | 1 | 0 | MISSED_BIN |
| bottle | 3 | 1.01 | 1.09 | 2.50 | 0.90 | 0.36 | 33.5 | 6.82 | 0 | 1 | INSIDE_BIN |
| paper | 1 | 0.31 | 0.33 | 0.64 | 0.00 | 0.11 | 22.3 | 4.48 | 0 | 0 | INSIDE_BIN |
| paper | 2 | 23.45 | 30.05 | 52.86 | 58.70 | 49.49 | - | 3.88 | 1 | 0 | MISSED_BIN |
| paper | 3 | 1.01 | 1.11 | 2.50 | 0.84 | 0.47 | 26.8 | 5.44 | 0 | 1 | INSIDE_BIN |
| can | 1 | 0.28 | 0.30 | 0.41 | 0.00 | 0.06 | 19.4 | 3.90 | 0 | 0 | INSIDE_BIN |
| can | 2 | 19.86 | 22.81 | 30.40 | 5.07 | 30.32 | - | 3.59 | 1 | 0 | MISSED_BIN |
| can | 3 | 0.97 | 1.06 | 2.50 | 0.87 | 0.53 | 20.8 | 4.28 | 0 | 1 | INSIDE_BIN |

![Overview of the three cases](../results/graphs_carry/overview_all_objects.png)
![Outcomes](../results/graphs_carry/overview_outcomes.png)
![Bottle: planned vs actual path](../results/graphs_carry/bottle/1_planned_vs_actual_path.png)
![Bottle: position error vs time](../results/graphs_carry/bottle/2_position_error_vs_time.png)
![Bottle: heading error vs time](../results/graphs_carry/bottle/3_heading_error_vs_time.png)
![Paper: planned vs actual path](../results/graphs_carry/paper/1_planned_vs_actual_path.png)
![Can: planned vs actual path](../results/graphs_carry/can/1_planned_vs_actual_path.png)
![Can: time, distance, final error](../results/graphs_carry/can/5_time_distance_final_error.png)

## 19. Performance comparison
* **Accuracy.** Mean tracking error averaged over the objects: 0.55 cm (ideal), 64.6 cm (non-ideal, no PID),
  1.00 cm (non-ideal, PID). Control reduces the error about 65 times and brings it close to the ideal baseline,
  although the disturbances are still acting. The 2.50 cm maximum in case 3 occurs at t = 0, when the re-plan starts
  from the noisy measured pose; after 2 s the maximum is 1.64-1.82 cm.
* **Safety.** Collisions 0 / 3 / 0 (ideal / no PID / PID). In case 3 the minimum clearance to the obstacles was
  0.50-0.65 m.
* **Task success.** Sorted 3/3, 0/3, 3/3.
* **Cost of robustness.** Path efficiency 95.2-97.2 % (3-5 % longer route); time to goal between 0.5 s faster and
  4.4 s slower than ideal; 44-136 ms of planning per re-plan.
* **Heading.** Without feedback, unequal slip and contact turned the robot by up to 58.7 deg (paper). With the heading
  PID it stayed below 0.90 deg.
Conclusion of the comparison: path planning alone is optimal only in an ideal world. In a realistic world, feedback
control (against drift) and sensing with re-planning (against environment changes) are both necessary.

## 20. Limitations
* **Perception.** The recorded runs used a simulated camera sensor (field of view, range and distance-dependent
  noise; no image and no occlusion), because worlds with real camera devices would not open on the development PC
  (graphics). The real-image pipeline (`vision.py`) is implemented and was verified offline and in a mock run, but
  not in Webots. Classification is colour-based (not deep learning).
* **Ground truth used:** the robot pose comes from the Supervisor (plus artificial noise in the experiments) as a
  stand-in for odometry or SLAM; the bin positions are a known map; a camera grasp target that disagrees with the
  localisation by more than 8 mm would be replaced by the Supervisor position;
  collision counting, release aiming and inside-bin checks use true positions (evaluation).
* **Slip** is a kinematic model, because Webots tyre friction gives almost no slip at 0.2 m/s.
* **Objects** have simplified collision shapes (cylinders; the paper's visual mesh is a crumpled wad).
* **Statistics:** one deterministic run per case; no repeated trials with different seeds.

## 21. Conclusion
The project delivers a working autonomous mobile manipulator in Webots. It perceives waste with a camera sensor, classifies
it, plans collision-free routes with A*, controls the omnidirectional base with PID, and picks and sorts each object
with verified IK grasps. The three-case study answers the central question with real data. With ideal assumptions,
planning alone works (3/3, 0.55 cm). Under realistic slip, noise and unexpected obstacles, the same plan fails
completely (0/3, collisions, up to 3.5 m error). Adding feedback control and sensor-triggered re-planning restores
reliable operation (3/3, about 1 cm error, 0 collisions) at a small cost in path length and time.

## 22. Future work
* Replace the Supervisor pose with wheel odometry + an EKF, or visual SLAM, and remove the remaining ground-truth fallbacks.
* Use a CNN (e.g. a YOLO-style detector) on the camera images to classify waste by appearance instead of colour.
* Use a depth camera / RGB-D for 3D grasp pose estimation on irregular objects.
* Dynamic obstacles (moving people or robots) with D* Lite or velocity obstacles.
* Model-predictive control for smoother tracking near obstacles.
* Many trials with different seeds and obstacle layouts to report means and confidence intervals.
* Transfer to a real KUKA YouBot or a low-cost mobile manipulator.

## 23. References
1. P. E. Hart, N. J. Nilsson, B. Raphael, "A Formal Basis for the Heuristic Determination of Minimum Cost Paths,"
   *IEEE Transactions on Systems Science and Cybernetics*, vol. 4, no. 2, pp. 100-107, 1968.
2. O. Michel, "Webots: Professional Mobile Robot Simulation," *International Journal of Advanced Robotic Systems*,
   vol. 1, no. 1, pp. 39-42, 2004.
3. R. Bischoff, U. Huggenberger, E. Prassler, "KUKA youBot - a mobile manipulator for research and education,"
   *IEEE International Conference on Robotics and Automation (ICRA)*, 2011.
4. R. Siegwart, I. R. Nourbakhsh, D. Scaramuzza, *Introduction to Autonomous Mobile Robots*, 2nd ed., MIT Press, 2011.
5. J. J. Craig, *Introduction to Robotics: Mechanics and Control*, 3rd ed., Pearson, 2005.
6. K. J. Astrom, R. M. Murray, *Feedback Systems: An Introduction for Scientists and Engineers*, Princeton University
   Press, 2008.
7. S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press, 2005.
8. P. Corke, *Robotics, Vision and Control*, 2nd ed., Springer, 2017.
9. R. Hartley, A. Zisserman, *Multiple View Geometry in Computer Vision*, 2nd ed., Cambridge University Press, 2004.
10. H. Taheri, B. Qiao, N. Ghaeminezhad, "Kinematic Model of a Four Mecanum Wheeled Mobile Robot," *International
    Journal of Computer Applications*, vol. 113, no. 3, 2015.
11. G. E. Uhlenbeck, L. S. Ornstein, "On the Theory of the Brownian Motion," *Physical Review*, vol. 36, p. 823, 1930.
12. Cyberbotics, *Webots R2025a Reference Manual* (Camera, Motor, Supervisor), https://cyberbotics.com/doc/reference
