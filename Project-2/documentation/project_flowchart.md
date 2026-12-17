# Project flowchart (final implemented system)

Render: paste the Mermaid block into https://mermaid.live or use the VS Code Mermaid preview.

```mermaid
flowchart TD
    A([START]) --> B[Load 3D world: arena, 3 waste items, 3 bins, KUKA YouBot]
    B --> C[Init wheels, arm joints + sensors, gripper, camera sensor]
    C --> C1[Rotation-sign test of the omnidirectional base]
    C1 --> D[LOOK AROUND with the camera sensor]
    D --> D2[Objects in the field of view -> estimated positions with noise]
    D2 --> E[Classify by colour: blue = plastic, grey = can, white = paper -> choose bin]
    E --> F[Choose visiting order: shortest A* cost first]
    F --> G[Build occupancy grid 0.1 m: walls, bins, detected waste, inflated by robot radius]
    G --> H[A* path to a pick pose around the object]
    H --> I{Path found?}
    I -- No --> I2[Report / skip object]
    I -- Yes --> J[PID waypoint driving, body-frame velocities, heading hold]
    J --> L[Face the object, fix stand-off distance]
    L --> L2[Close-range camera look -> grasp target]
    L2 --> M[Inverse kinematics: arm1 yaw + planar 3-link IK, joint limits, FK check]
    M --> N{Reachable?}
    N -- No --> N2[Reposition / abort]
    N -- Yes --> O[Open gripper, pre-grasp pose, straight-line approach]
    O --> R[Close gripper, detect finger stall]
    R --> S[Lift 12 cm, lift test]
    S --> T{Object held?}
    T -- No --> T2[Open, retreat, home, look again, retry]
    T2 --> L
    T -- Yes --> U[Carry pose: object bottom above the bin wall]
    U --> W[A* path to the correct bin dock point]
    W --> X1{Test case}
    X1 -- 1 IDEAL --> X2[Open-loop tracking: no slip, no noise, clear arena]
    X1 -- 2 NON-IDEAL no PID --> X3[Slip + noise + unexpected obstacles, follow the first plan blindly]
    X1 -- 3 NON-IDEAL with PID --> X4[Same disturbances; PID on measured pose; camera sensor watches the route]
    X4 --> X5{Camera: obstacle blocks the remaining path?}
    X5 -- Yes --> X6[A* RE-PLAN from the current pose]
    X6 --> X4
    X5 -- No --> Y[Arrive at dock point]
    X2 --> Y
    X3 --> Y
    Y --> Z[Aim the OBJECT over the bin interior, open gripper]
    Z --> AB[Check: object resting inside the bin]
    AB --> AC[Leave diagonally up/back, arm home, back away]
    AC --> AD{More waste?}
    AD -- Yes --> F
    AD -- No --> AE[Save CSV per object: planned vs actual pose, errors, collisions, re-plans]
    AE --> AF[make_graphs.py: summary, 5 graphs per object, overview, results table]
    AF --> AI([END])
```

Notes
* In DEMO mode the test-case branch is not used: the robot drives with the normal PID waypoint follower.
* The A* grid, the visiting order and the grasp target use the camera estimates. The Supervisor
  (simulation ground truth) is used for the robot pose (stand-in for localisation), for the known bin
  map, as a fallback when a camera estimate disagrees too much, and for evaluation (errors, collisions,
  inside-bin checks). See the limitations section of the report.
