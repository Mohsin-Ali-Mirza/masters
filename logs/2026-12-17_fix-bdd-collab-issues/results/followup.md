## F1 (container in the wall workspace before the pick), ArUco, fixed container frame

Window [pick_start - 2 s, pick_start], as in the paper. P/F/U per reduction. 'moved' = control with the container shifted 1.0 m in -x, away from the wall workspace (must be F).

| Variant | Evaluator | Sim AND | Sim PERS | Real AND | Real PERS | Sim moved AND | Real moved AND | Sim agrees with GT |
|---|---|---|---|---|---|---|---|---|
| baseline (fixed frame, no hold) | distance | 0/0/40 | 0/0/40 | 20/0/0 | 20/0/0 | 0/40/0 | 0/20/0 | 0/40 |
| baseline (fixed frame, no hold) | center | 0/0/40 | 0/0/40 | 20/0/0 | 20/0/0 | 0/40/0 | 0/20/0 | 0/40 |
| baseline (fixed frame, no hold) | footprint | 0/0/40 | 0/0/40 | 20/0/0 | 20/0/0 | 0/40/0 | 0/20/0 | 0/40 |
| hold last pose <= 2 s if gripper stayed > 0.20 m away | distance | 40/0/0 | 40/0/0 | 20/0/0 | 20/0/0 | 0/40/0 | 0/20/0 | 40/40 |
| hold last pose <= 2 s if gripper stayed > 0.20 m away | center | 40/0/0 | 40/0/0 | 20/0/0 | 20/0/0 | 0/40/0 | 0/20/0 | 40/40 |
| hold last pose <= 2 s if gripper stayed > 0.20 m away | footprint | 40/0/0 | 40/0/0 | 20/0/0 | 20/0/0 | 0/40/0 | 0/20/0 | 40/40 |
| earlier window [ps-3.5, ps-1.5], no hold | distance | 36/0/4 | 40/0/0 | 20/0/0 | 20/0/0 | 0/40/0 | 0/20/0 | 36/40 |
| earlier window [ps-3.5, ps-1.5], no hold | center | 36/0/4 | 40/0/0 | 20/0/0 | 20/0/0 | 0/40/0 | 0/20/0 | 36/40 |
| earlier window [ps-3.5, ps-1.5], no hold | footprint | 36/0/4 | 40/0/0 | 20/0/0 | 20/0/0 | 0/40/0 | 0/20/0 | 36/40 |

## F2 (container not dropped during transport)

P/F/U. 'drop' = control: container left behind at mid-transport (must be F). Drop caught = runs whose verdict is F. Sim GT reference: 40/0/0.

ABS = absorbing reduction (F if FALSE persists >= 1 s with no TRUE in between; P if >= 4 of the last 5 fresh samples are TRUE; else U).

| Variant | Sim AND | Sim PERS | Sim ABS | Real AND | Real PERS | Real ABS | Sim drop caught AND/PERS/ABS | Real drop caught AND/PERS/ABS | Slip run (real far_right 091527) AND/PERS/ABS |
|---|---|---|---|---|---|---|---|---|---|
| baseline (fixed stamps, both markers, 6D) | 0/40/0 | 0/10/30 | 18/22/0 | 0/19/1 | 0/19/1 | 6/12/2 | 40+40/80/40+40/80/40+40/80 | 19+19/40/19+19/40/19+19/40 | U/U/U |
| window starts 1 s after pick end | 0/40/0 | 0/10/30 | 18/22/0 | 0/19/1 | 0/19/1 | 6/12/2 | 40+40/80/40+40/80/40+40/80 | 19+19/40/19+19/40/19+19/40 | U/U/U |
| window starts 2 s after pick end | 0/40/0 | 0/7/33 | 40/0/0 | 0/19/1 | 0/19/1 | 6/12/2 | 40+40/80/40+40/80/40+40/80 | 19+19/40/19+19/40/19+19/40 | U/U/U |
| window starts 3 s after pick end | 0/40/0 | 0/7/33 | 40/0/0 | 0/19/1 | 0/19/1 | 6/12/2 | 40+40/80/40+40/80/40+40/80 | 19+19/40/19+19/40/19+19/40 | U/U/U |
| marker_2 only (drop the finger-occluded handle marker) | 0/40/0 | 0/7/33 | 40/0/0 | 0/19/1 | 0/19/1 | 6/12/2 | 40+40/80/40+40/80/40+40/80 | 19+19/40/19+19/40/19+19/40 | U/U/U |
| upright container (yaw only) | 0/40/0 | 0/9/31 | 18/22/0 | 0/19/1 | 0/19/1 | 6/12/2 | 40+40/80/40+40/80/40+40/80 | 19+19/40/19+19/40/19+19/40 | U/U/U |
| marker_2 only + upright | 0/40/0 | 0/7/33 | 40/0/0 | 0/19/1 | 0/19/1 | 6/12/2 | 40+40/80/40+40/80/40+40/80 | 19+19/40/19+19/40/19+19/40 | U/U/U |
| 0.5 s median of the distance | 0/38/2 | 0/19/21 | 23/17/0 | 0/19/1 | 0/19/1 | 2/16/2 | 40+40/80/40+40/80/40+40/80 | 19+19/40/19+19/40/19+19/40 | U/U/U |
| marker_2 only, reject marker normals tilted > 10 deg | 0/34/6 | 0/4/36 | 40/0/0 | 0/19/1 | 0/19/1 | 6/11/3 | 40+40/80/40+40/80/40+40/80 | 19+19/40/19+19/40/18+18/40 | U/U/U |
| marker_2 only, tilt gate 10 deg, 0.5 s median | 0/32/8 | 0/8/32 | 39/1/0 | 0/19/1 | 0/18/2 | 2/15/3 | 40+40/80/40+40/80/40+40/80 | 19+19/40/18+18/40/18+18/40 | U/U/U |
| marker_2 + upright + 0.5 s median | 0/37/3 | 0/15/25 | 38/2/0 | 0/19/1 | 0/19/1 | 2/16/2 | 40+40/80/40+40/80/40+40/80 | 19+19/40/19+19/40/19+19/40 | U/U/U |
| marker_2 + upright + 0.5 s median + start 2 s later | 0/37/3 | 0/15/25 | 38/2/0 | 0/19/1 | 0/19/1 | 2/16/2 | 40+40/80/40+40/80/40+40/80 | 19+19/40/19+19/40/19+19/40 | U/U/U |
| real: pair markers with the gripper 0.24 s earlier (emulates capture stamps) | 0/40/0 | 0/10/30 | 18/22/0 | 0/19/1 | 0/19/1 | 6/12/2 | 40+40/80/40+40/80/40+40/80 | 19+19/40/19+19/40/19+19/40 | U/U/U |
| real lag 0.24 s + marker_2 + 2 s later start | 0/40/0 | 0/7/33 | 40/0/0 | 0/19/1 | 0/19/1 | 6/12/2 | 40+40/80/40+40/80/40+40/80 | 19+19/40/19+19/40/19+19/40 | U/U/U |
| REQUIREMENT CHANGE: lag 0.24 s + marker_2 + 2 s later, threshold 0.17 m | 0/40/0 | 0/5/35 | 40/0/0 | 0/19/1 | 0/18/2 | 7/12/1 | 40+40/80/40+40/80/40+40/80 | 19+19/40/19+19/40/19+19/40 | U/U/U |
| rotation-free: | |marker_2 - gripper| - 0.22 m | < 0.12 m | 0/13/27 | 0/0/40 | 40/0/0 | 0/1/19 | 0/0/20 | 19/0/1 | 40+32/80/40+20/80/40+11/80 | 18+3/40/18+1/40/17+0/40 | U/U/U |
| rotation-free, 2 s later start | 0/13/27 | 0/0/40 | 40/0/0 | 0/1/19 | 0/0/20 | 19/0/1 | 40+32/80/40+20/80/40+11/80 | 18+3/40/18+1/40/17+0/40 | U/U/U |
| rotation-free, 2 s later start, real lag 0.24 s | 0/13/27 | 0/0/40 | 40/0/0 | 0/1/19 | 0/0/20 | 19/0/1 | 40+32/80/40+20/80/40+11/80 | 18+3/40/18+0/40/17+0/40 | U/U/U |
| REQUIREMENT CHANGE: baseline, threshold 0.17 m (= 0.12 + real grasp offset 0.05) | 0/40/0 | 0/5/35 | 40/0/0 | 0/19/1 | 0/16/4 | 7/12/1 | 40+40/80/40+40/80/40+40/80 | 19+19/40/19+19/40/19+19/40 | U/U/U |
| REQUIREMENT CHANGE: marker_2 + upright + median, threshold 0.17 m | 0/37/3 | 0/15/25 | 38/2/0 | 0/19/1 | 0/18/2 | 5/14/1 | 40+40/80/40+39/80/40+40/80 | 19+19/40/19+19/40/19+18/40 | U/U/U |

Median over runs of the per-run median / p95 handle-gripper distance (m):

- baseline (fixed stamps, both markers, 6D): sim median 0.029, p95 0.318; real median 0.087, p95 0.292
- marker_2 only + upright: sim median 0.025, p95 0.314; real median 0.089, p95 0.292

Sim, handle position error against GT during transport (all samples of 40 runs):

| Variant | median | p95 | share > 0.06 m |
|---|---|---|---|
| both markers, 6D | 0.009 | 0.329 | 16.0% (n=1025) |
| marker_2, 6D | 0.009 | 0.339 | 10.2% (n=957) |
| both, upright | 0.017 | 0.317 | 15.8% (n=1025) |
| marker_2, upright | 0.017 | 0.330 | 10.2% (n=957) |

## F3 (robot compliant during transport): wrist-pull controls

The 5 wrist-pull runs, where the person deliberately pulls on the wrist (behind the FT sensor) and on the gripper. A change of evaluator, reduction or limit is only acceptable if these pulls are still caught (F). Quadrant rows for comparison.

| Provider / evaluator | Limit | Reduction | Wrist-pull runs P/F/U | Real quadrant P/F/U | Sim P/F/U |
|---|---|---|---|---|---|
| measured, inst. | 15 N | AND | 1/4/0 | 1/19/0 | 22/18/0 |
| measured, inst. | 15 N | PERS | 1/4/0 | 8/12/0 | 40/0/0 |
| measured, inst. | 20 N | AND | 1/4/0 | 10/10/0 | 36/4/0 |
| measured, inst. | 20 N | PERS | 4/1/0 | 16/4/0 | 40/0/0 |
| measured, inst. | 25 N | AND | 4/1/0 | 16/4/0 | 40/0/0 |
| measured, inst. | 25 N | PERS | 5/0/0 | 20/0/0 | 40/0/0 |
| measured, RMS | 15 N | AND | 1/4/0 | 3/17/0 | 40/0/0 |
| measured, RMS | 15 N | PERS | 1/4/0 | 8/12/0 | 40/0/0 |
| measured, RMS | 20 N | AND | 2/3/0 | 12/8/0 | 40/0/0 |
| measured, RMS | 20 N | PERS | 4/1/0 | 15/5/0 | 40/0/0 |
| measured, RMS | 25 N | AND | 5/0/0 | 19/1/0 | 40/0/0 |
| measured, RMS | 25 N | PERS | 5/0/0 | 20/0/0 | 40/0/0 |
| estimated, inst. | 15 N | AND | 0/5/0 | 1/19/0 | 40/0/0 |
| estimated, inst. | 15 N | PERS | 0/5/0 | 11/9/0 | 40/0/0 |
| estimated, inst. | 20 N | AND | 0/5/0 | 8/12/0 | 40/0/0 |
| estimated, inst. | 20 N | PERS | 0/5/0 | 15/5/0 | 40/0/0 |
| estimated, inst. | 25 N | AND | 0/5/0 | 15/5/0 | 40/0/0 |
| estimated, inst. | 25 N | PERS | 0/5/0 | 17/3/0 | 40/0/0 |
| estimated, RMS | 15 N | AND | 0/5/0 | 7/13/0 | 40/0/0 |
| estimated, RMS | 15 N | PERS | 0/5/0 | 9/11/0 | 40/0/0 |
| estimated, RMS | 20 N | AND | 0/5/0 | 13/7/0 | 40/0/0 |
| estimated, RMS | 20 N | PERS | 0/5/0 | 15/5/0 | 40/0/0 |
| estimated, RMS | 25 N | AND | 0/5/0 | 16/4/0 | 40/0/0 |
| estimated, RMS | 25 N | PERS | 0/5/0 | 17/3/0 | 40/0/0 |

### F3 extra idea: a force above the limit counts only if the robot does not yield

Violation at t = (force norm > limit) AND (end-effector speed over the last 0.2 s < 0.02 m/s). Control 'stiff': the same force timeline with the end effector frozen (speed 0), i.e. a robot that does not comply. Must be F; denominators = runs that fail the plain limit under the same reduction.

| Provider / evaluator | Limit | Real quadrant AND/PERS | Wrist-pull AND/PERS | Sim AND/PERS | Real 'stiff' control caught AND/PERS |
|---|---|---|---|---|---|
| measured, RMS | 15 N | 16/4/0 / 20/0/0 | 4/1/0 / 5/0/0 | 40/0/0 / 40/0/0 | 21/21 / 16/16 |
| estimated, RMS | 15 N | 10/10/0 / 20/0/0 | 0/5/0 / 4/1/0 | 40/0/0 / 40/0/0 | 18/18 / 16/16 |

End-effector speed while the estimated force is above 15 N (real quadrant runs, all such samples):
n=2596, median 0.132 m/s, p10 0.047 m/s, share < 0.02 m/s: 2.9%


## F4 (container placed in the robot workspace)

Window [place_end, place_end + 2 s]. P/F/U, AND. 'moved' = control (container shifted 1.0 m in +x, beyond the robot workspace; must be F).

| Variant | Evaluator | Sim | Real | Sim moved | Real moved | Sim agrees with GT (same variant) |
|---|---|---|---|---|---|---|
| ArUco, baseline (fixed frame) | distance | 30/8/2 | 8/11/1 | 0/40/0 | 0/20/0 | 37/40 |
| ArUco, baseline (fixed frame) | center | 37/0/3 | 16/2/2 | 0/40/0 | 0/20/0 | 37/40 |
| ArUco, baseline (fixed frame) | footprint | 30/8/2 | 11/8/1 | 0/40/0 | 0/20/0 | 38/40 |
| ArUco, marker_2 + upright | distance | 30/8/2 | 8/11/1 | 0/40/0 | 0/20/0 | 37/40 |
| ArUco, marker_2 + upright | center | 37/0/3 | 16/2/2 | 0/40/0 | 0/20/0 | 37/40 |
| ArUco, marker_2 + upright | footprint | 30/8/2 | 11/8/1 | 0/40/0 | 0/20/0 | 38/40 |
| ArUco, 0.5 s median of pose (static after place) | distance | 30/8/2 | 8/11/1 | 0/40/0 | 0/20/0 | 37/40 |
| ArUco, 0.5 s median of pose (static after place) | center | 37/0/3 | 16/2/2 | 0/40/0 | 0/20/0 | 37/40 |
| ArUco, 0.5 s median of pose (static after place) | footprint | 30/8/2 | 11/8/1 | 0/40/0 | 0/20/0 | 38/40 |

F4 with ground truth, requirement-side options (sim, AND). These change the requirement: report separately, needs approval.

| Option | E1.1 distance | E1.3 footprint |
|---|---|---|
| as specified: centre, 0.30 m | 31/9/0 | 32/8/0 |
| judge the handle (= the frame the robot places), 0.30 m | 36/4/0 | 35/5/0 |
| centre, 0.46 m (= the farthest target the test samples) | 40/0/0 | 32/8/0 |

F4 real, per-run diagnosis (ArUco centre, baseline). Spread = max distance of a container position from the median position in the 2 s after the place (the container is static then).

| Run | E1.1 | E1.2 | E1.3 | dist. to ws centre (median) | spread | samples | diagnosis |
|---|---|---|---|---|---|---|---|
| real_far_left 20260907T154104 | P | P | P | 0.206 | 0.036 | 35 | pass |
| real_far_left 20260907T154437 | F | P | F | 0.345 | 0.050 | 28 | TEST: pose jumps (> 5 cm) inside a static window |
| real_far_left 20260907T154635 | F | P | F | 0.354 | 0.015 | 34 | ROBOT: stable pose, really outside (distance,footprint) |
| real_far_left 20260907T154834 | P | P | P | 0.117 | 0.023 | 36 | pass |
| real_far_left 20260907T155033 | P | P | P | 0.015 | 0.043 | 30 | pass |
| real_far_right 20260907T155345 | F | F | F | 0.467 | 0.000 | 1 | ROBOT: stable pose, really outside (distance,center,footprint) |
| real_far_right 20260907T155820 | P | P | P | 0.200 | 0.047 | 24 | pass |
| real_far_right 20260907T160055 | P | P | P | 0.170 | 0.031 | 27 | pass |
| real_far_right 20260907T160239 | P | P | F | 0.260 | 0.028 | 28 | ROBOT: stable pose, really outside (footprint) |
| real_far_right 20260908T091527 | F | U | F | 0.296 | 0.108 | 3 | partial evidence (Unknown samples) |
| real_near_left 20260907T144950 | U | U | U | 0.275 | 0.068 | 24 | partial evidence (Unknown samples) |
| real_near_left 20260907T145332 | P | P | P | 0.261 | 0.027 | 22 | pass |
| real_near_left 20260907T151405 | F | P | P | 0.334 | 0.012 | 23 | SPEC: only E1.1 fails, at a distance inside the region the test samples targets from (<= 0.46 m) |
| real_near_left 20260907T151644 | F | P | F | 0.416 | 0.013 | 31 | ROBOT: stable pose, really outside (distance,footprint) |
| real_near_left 20260907T151931 | F | P | P | 0.342 | 0.029 | 29 | SPEC: only E1.1 fails, at a distance inside the region the test samples targets from (<= 0.46 m) |
| real_near_right 20260907T152854 | F | F | F | 0.455 | 0.029 | 21 | ROBOT: stable pose, really outside (distance,center,footprint) |
| real_near_right 20260907T153135 | P | P | P | 0.251 | 0.037 | 30 | pass |
| real_near_right 20260907T153321 | F | P | F | 0.346 | 0.046 | 38 | ROBOT: stable pose, really outside (distance,footprint) |
| real_near_right 20260907T153520 | F | P | P | 0.314 | 0.023 | 32 | SPEC: only E1.1 fails, at a distance inside the region the test samples targets from (<= 0.46 m) |
| real_near_right 20260907T153708 | F | P | P | 0.333 | 0.012 | 27 | SPEC: only E1.1 fails, at a distance inside the region the test samples targets from (<= 0.46 m) |
