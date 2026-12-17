# START HERE - Autonomous Mobile Manipulator for Waste Collection and Sorting (Webots R2025a)

A KUKA YouBot detects three kinds of waste with its camera sensor and classifies them by colour (blue plastic bottle,
grey aluminium can, white crumpled paper). It **plans its own collision-free route with A\***, drives there with PID
control, **picks each object with inverse kinematics**, carries it to the correct bin and drops it in.
Three test cases were recorded:

| Case | Name (`TEST_MODE`) | What happens |
|---|---|---|
| 1 | `IDEAL` | No slip, no sensor noise, no obstacles, no feedback. Path planning only. Baseline. |
| 2 | `NON_IDEAL_NO_PID` | Wheel slip + sensor noise + unexpected obstacles. The robot just follows its first plan. |
| 3 | `NON_IDEAL_WITH_PID` | Same slip, noise (same seed) and obstacles + PID feedback + obstacle detection + A\* re-planning. |

## 1. Folder layout
Keep `free-street-litter-sampler` NEXT TO the `Project` folder (the world loads the waste models from
`../../free-street-litter-sampler/...`).

```
AI Robotics/
├── free-street-litter-sampler/          waste 3D models (bottle, can, paper)
└── Project/
    ├── START_HERE.md                    this file
    ├── worlds/waste_sorting_world.wbt   the world (arena, waste, bins, robot)
    ├── protos/Youbot.proto              robot model (gripper stroke patched to 0.07 m)
    ├── controllers/waste_collection_controller/   the robot program (all files needed)
    │   ├── waste_collection_controller.py  main: DEMO / CARRY_EXPERIMENT / EXPERIMENT
    │   ├── config.py           all settings (RUN_MODE, TEST_MODE, PID gains, slip, noise ...)
    │   ├── perception.py       camera sensor, look-around, close-range look
    │   ├── vision.py           real-camera image processing (implemented, tested offline)
    │   ├── navigation.py       wheels, A* planner, PID driving
    │   ├── arm_kinematics.py   forward / inverse kinematics of the arm
    │   ├── manipulation.py     pick (grip + lift test), carry, place
    │   ├── experiments.py      the 3 test cases, obstacles, re-planning, CSV, video
    │   ├── disturbance_models.py  wheel slip + sensor noise
    │   └── data_logger.py      CSV columns and metrics
    ├── analysis/make_graphs.py          graphs + results table from the CSV files
    ├── results/                         CSV files, summary, graphs_carry/, carry_results_table.md
    ├── videos/                          the 4 recorded videos
    └── documentation/                   flowchart, methodology, performance analysis, final report
```

## 2. Videos (already recorded)
| Video | Shows |
|---|---|
| `videos/carry_video1_ideal.mp4` | Case 1: ideal |
| `videos/carry_video2_nonideal_without_pid.mp4` | Case 2: non-ideal without PID |
| `videos/carry_video3_nonideal_with_pid.mp4` | Case 3: non-ideal with PID + re-planning |
| `videos/final_demo.mp4` | Full demo: detect, classify, plan, pick, carry, sort all 3 objects |

## 3. How to run again
1. Open `worlds/waste_sorting_world.wbt` in Webots.
2. In `controllers/waste_collection_controller/config.py` (near line 135) set `RUN_MODE` and `TEST_MODE`:

| Run | `RUN_MODE` | `TEST_MODE` |
|---|---|---|
| Demo | `"DEMO"` | any |
| Case 1 | `"CARRY_EXPERIMENT"` | `"IDEAL"` |
| Case 2 | `"CARRY_EXPERIMENT"` | `"NON_IDEAL_NO_PID"` |
| Case 3 | `"CARRY_EXPERIMENT"` | `"NON_IDEAL_WITH_PID"` |

3. Save, **File > Reload World**, press **Run**.
4. At the end wait for `INFO: Video creation finished` before reloading.

Graphs (normal Python, not Webots):
```
cd Project/analysis
python make_graphs.py carry
```

## 4. Harmless console lines
* `Device "cam_front" / "cam_left" was not found` - the world has no real camera devices, so the program uses the
  simulated camera sensor automatically.
* `finger::right too low requested position -2.4e-11` - rounding, ignore.
* `libx264 2pass failed to converge` - video encoder warning, ignore.
