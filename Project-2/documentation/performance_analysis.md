# Performance analysis

All numbers below come from the CSV files in `results/`, processed by `analysis/make_graphs.py carry` (which also
writes `results/carry_results_table.md`). Nothing is estimated or invented.

**Runs.** Final result set, recorded on 6 Dec 2026 in `worlds/waste_sorting_world.wbt` with the simulated camera sensor
for detection. Navigation, wheel slip, sensor noise, obstacles, IK grasping, transport and release are real Webots
runs. Videos: `videos/carry_video1_ideal.mp4` (252 s), `carry_video2_nonideal_without_pid.mp4` (205 s),
`carry_video3_nonideal_with_pid.mp4` (230 s), and the integrated demo `videos/final_demo.mp4` (272 s).

## 1. Results table (transport leg: pick pose -> bin, tracked)

| Object | Case | Mean err (cm) | RMSE (cm) | Max err (cm) | Max hdg err (deg) | Final err (cm) | Time to goal (s) | Distance (m) | Path eff. | Collisions | Re-plans | Result |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| bottle | 1 Ideal | 1.07 | 1.14 | 1.62 | 0.00 | 1.61 | 34.0 | 6.82 | 100 % | 0 | 0 | INSIDE_BIN |
| bottle | 2 Non-ideal, no PID | 150.56 | 205.31 | 347.23 | 4.38 | 347.22 | not reached | 3.12 | - | 1 | 0 | MISSED_BIN |
| bottle | 3 Non-ideal, PID | 1.01 | 1.09 | 2.50 | 0.90 | 0.36 | 33.5 | 6.82 | 97.1 % | 0 | 1 | INSIDE_BIN |
| paper | 1 Ideal | 0.31 | 0.33 | 0.64 | 0.00 | 0.11 | 22.3 | 4.48 | 100 % | 0 | 0 | INSIDE_BIN |
| paper | 2 Non-ideal, no PID | 23.45 | 30.05 | 52.86 | 58.70 | 49.49 | not reached | 3.88 | - | 1 | 0 | MISSED_BIN |
| paper | 3 Non-ideal, PID | 1.01 | 1.11 | 2.50 | 0.84 | 0.47 | 26.8 | 5.44 | 97.2 % | 0 | 1 | INSIDE_BIN |
| can | 1 Ideal | 0.28 | 0.30 | 0.41 | 0.00 | 0.06 | 19.4 | 3.90 | 100 % | 0 | 0 | INSIDE_BIN |
| can | 2 Non-ideal, no PID | 19.86 | 22.81 | 30.40 | 5.07 | 30.32 | not reached | 3.59 | - | 1 | 0 | MISSED_BIN |
| can | 3 Non-ideal, PID | 0.97 | 1.06 | 2.50 | 0.87 | 0.53 | 20.8 | 4.28 | 95.2 % | 0 | 1 | INSIDE_BIN |

Averages over the three objects:

| | Mean position error | Final error | Sorted |
|---|---|---|---|
| Case 1 Ideal | 0.55 cm | 0.59 cm | 3/3 |
| Case 2 Non-ideal, no PID | 64.6 cm | 142.3 cm | 0/3 |
| Case 3 Non-ideal, PID | 1.00 cm | 0.45 cm | 3/3 |

Re-planning took 44 ms (bottle), 136 ms (paper) and 48 ms (can). Minimum clearance to the unexpected obstacles in case 3
was 0.65, 0.50 and 0.65 m.

Graphs: `results/graphs_carry/overview_all_objects.png`, `overview_outcomes.png` and, per object,
`1_planned_vs_actual_path.png`, `2_position_error_vs_time.png`, `3_heading_error_vs_time.png`,
`4_performance_metrics.png`, `5_time_distance_final_error.png`.

## 2. What each case shows

**Case 1 - Ideal.** With no slip, no noise and a clear arena, open-loop tracking of the A* path is very accurate: mean
error 0.3-1.1 cm, path efficiency 100 %, all three objects inside their bins. The small remaining error comes from
the physics time step and the wheel dynamics at the speed ramps. This is the baseline: planning alone is enough only
when the world behaves exactly like the model.

**Case 2 - Non-ideal, no control.** Same planner, but the wheels slip (5 % mean, unequal per wheel) and there are
unexpected obstacles. Without feedback the robot does not notice that it drifts, and it does not see the obstacles.
* Every leg ended in a collision (first contact at 6.7 s for the can, 13.5 s for the bottle, 15.9 s for the paper).
  The bottle run was physically stopped by the obstacle and ended 3.47 m from its goal.
* Heading effect: unequal slip plus the push of the obstacle turned the robot by up to 58.7 deg (paper). Open-loop
  motion assumes the planned heading, so every later velocity command then points in the wrong direction.
* Result: 0/3 sorted (MISSED_BIN); navigation NOT_COMPLETED in every leg.
* Note on obstacles: cases 2 and 3 got identical obstacles for the bottle and the can. For the paper, case 2 got only
  the second obstacle. In case 2 the bottle had just missed its bin and was lying on the floor exactly where the
  on-route obstacle would go, and the generator never places an obstacle on top of a waste item. The leftover bottle
  blocked that area instead, and the robot still failed with fewer obstacles.

**Case 3 - Non-ideal with PID + obstacle detection + re-planning.** Identical slip, noise (seed 42) and obstacles.
* The camera sensor detected the obstacle blocking the route and A* re-planned once per leg (44-136 ms). The robot
  passed with at least 0.50 m clearance: 0 collisions.
* PID kept the robot about 1 cm from the moving reference (mean 0.97-1.01 cm) despite the slip; heading within 0.90 deg.
* The max error of exactly 2.50 cm in all three legs occurs at t = 0: the re-plan starts from the *measured* pose,
  which carries the 2 cm sensor noise. After t = 2 s the max error is 1.64-1.82 cm.
* The detour costs 3-5 % extra distance (path efficiency 95.2-97.2 %). Compared with case 1, the time to goal ranged
  from 0.5 s faster (bottle) to 4.4 s slower (paper).
* Result: 3/3 sorted.

## 3. Ideal planning vs non-ideal planning
* Ideal planning assumes a perfect map and perfect motion: one A* plan computed at the start is executed blindly. It
  is optimal (shortest path) but brittle - one unexpected box or a few per cent of wheel slip breaks it.
* Non-ideal planning closes two loops: (1) the **control loop** (PID on the measured pose, 31 Hz) removes the drift
  caused by slip; (2) the **planning loop** (sensor -> map -> A* re-plan when the remaining path is blocked) handles
  changes in the environment. The price is a slightly longer route and tens of milliseconds of computation, against
  a 65x smaller mean error (64.6 cm -> 1.0 cm) and 3/3 instead of 0/3 successful sorts.

## 4. Grasping and perception
* IK accuracy: FK(IK(x)) error 0.00 mm for every grasp; the finger grasp tolerance is about +-5 mm.
* Detection used the simulated camera sensor (field of view, range, noise growing with distance); close-range estimates
  were accurate to a few millimetres, enough for the grasp.
* The real image-processing pipeline (`vision.py`) is implemented. On ray-traced test images at 256 x 192 it gave
  0.3-0.9 mm close-range error. It could not be run in Webots because the camera worlds would not open on the
  development PC (graphics).

## 5. Threats to validity
* Slip is a kinematic model, not tyre physics (Webots friction gives almost no slip at 0.2 m/s).
* The robot pose comes from the Supervisor plus artificial noise; there is no real odometry or SLAM.
* One run per case (deterministic seed); repeating with several seeds would give confidence intervals.
* Detection used a simulated camera sensor, not real images.
