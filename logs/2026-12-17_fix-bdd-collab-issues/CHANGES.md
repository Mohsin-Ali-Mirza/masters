# What was changed in Round 1 and Round 2, and how the results moved

Round 1 = LOG.md steps 1–15: fixes in the source code (branch `fix/paper-issues` in the source repos,
patches in `diffs/`), evaluated offline on all recorded runs, plus one live sim run.
Round 2 = LOG.md steps 16–17: further fixes tried **offline only**. None of them is in the source code yet.
Each Round 2 fix was checked against an injected failure that it must still catch.

† = changes the requirement itself; someone has to approve it before it is used.

## 1. Round 1 changes (in the code)

| # | Change | Where | Problem it addresses | Effect on the results |
|---|---|---|---|---|
| 1.1 | Real execution model also publishes the gripper frame `g_pinch` to TF | `bdd_collab_bhv_cpp/models/collab_icra/collab_icra_real.robmot` | On the real robot F2 could never be evaluated online: every sample was "expected 2 inputs" | Real F2: 0/0/20 (all Unknown) → 0/19/1 (evaluable). Generated and compiled; not run on the robot |
| 1.2 | Marker poses stamped with the image capture time; object node keeps the source stamp, runs at 20 Hz instead of 2 Hz, no repeated TF | `aruco_perception` (`detect_objects_node.py`, `object_pose_node.py`) | Poses up to 0.5 s old were stamped as "now", so F2 paired a stale container with a fresh gripper | Live: the true container pose age is 0.36 s, which the old stamps showed as 0.04 s. No verdict changes on its own: the remaining errors are marker errors |
| 1.3 | New `drawer_root` frame: the ArUco "container" is now the container centre, not the handle | `aruco_perception/config/table_setup.yml`, `bdd_collab_bhv_cpp` `markers.yml` + `collab_sim_perception.yml` | Every camera F1/F4 check measured the handle, 0.12 m from the centre | Camera centre agrees with GT to 4.4 mm (sim). Real F1 distance 19/1/0 → 20/0/0. Real F4 distance 14/5/1 → 8/11/1 (more fails, now measured at the right point) |
| 1.4 | Inputs too far apart in time give **Unknown** instead of being dropped silently; duplicate re-deliveries ignored | `bdd-dsl/src/bdd_dsl/models/observation.py` | Code contradicted the paper's RQ3 claim | Missing evidence is now visible as Unknown |
| 1.5 | Optional run-level reduction "a violation must last ≥ 0.25 s" (default stays the paper's AND) | `bdd-dsl` (`make_trin_policy_persistent`), `bdd_exec_ros2` (`fluent_reduction`, `min_violation_duration`) | One bad sample out of thousands failed a whole run | Sim F3 measured inst. 22/18 → 40/0. Real F3 1–7 → 8–11 passes |
| 1.6 | Documented, not changed: F3 limit sensitivity, F4 spec mismatch, scenario oracle, run selection, Table IV discrepancies, typos | `PAPER_CORRECTIONS.md`, `results/tables.md` | Requirement decisions and reporting gaps | – |

## 2. Round 2 changes (offline only, each with a control)

| # | Change | Fluent | Result | Control (must still be caught) | Status |
|---|---|---|---|---|---|
| 2.1 | **Hold the last seen container pose** for up to 2 s while the gripper stays > 0.20 m away (a static container nobody touched cannot have moved) | F1 camera | Sim 0/0/40 → **40/0/0**; real stays 20/0/0; agrees with GT 40/40 | Container moved 1 m: 40/40 sim, 20/20 real caught | Works; candidate for the code |
| 2.2 | **"A drop is absorbing"** run-level rule: fail only if "too far" lasts ≥ 1 s with no OK sample in between; pass if ≥ 4 of the last 5 fresh samples are OK; else Unknown. Together with **marker_2 only** (marker_1 is covered by the fingers, 9.4 cm bias) or **starting 2 s after the pick** | F2 | Sim 0/40/0 → **40/0/0** (= GT). Real 0/19/1 → 6/12/2 | Fake drops at 50 % and late in the transport: sim 80/80, real 38/40 (2 misses = slip run, stays Unknown) | Works in sim; candidate for the code |
| 2.3 | Tried for real F2: later window, yaw-only container, 0.5 s median, 10° tilt gate, 0.24 s lag compensation | F2 | No real improvement beyond 2.2 | Passed | Not useful |
| 2.4 | Tried: ignore the marker's angle, check only that marker_2 stays ≈ 0.22 m from the gripper | F2 | Real 19/0/1 | **Failed**: missed most late drops (sim 11/40, real 0/20) | Rejected |
| 2.5 | † F2 limit 0.17 m (= 0.12 m + the real robot's 0.05 m grasp offset) | F2 | Real 7/12/1 | 38/40 | Requirement option |
| 2.6 | Checked every F3 limit/evaluator option against the 5 wrist-pull runs; † estimated RMS at **20 N** | F3 | Real est. RMS 9/11/0 → **15/5/0**; sim 40/0/0 | Wrist pulls 5/5 caught by the estimated wrench in every option | Requirement option |
| 2.7 | Idea: force above the limit counts only if the arm is not moving | F3 | Real 20/0/0; the arm moves at 0.13 m/s median under > 15 N | Stiff-robot fake caught 16/16, but 4 of 5 wrist pulls then pass | Changes what F3 means; requirement option |
| 2.8 | Judge GT at the handle instead of the container centre | F4 GT | 31/9 → **36/4**, 32/8 → **35/5** = exactly the paper's numbers | – | Explains the paper's irreproducible rows (not a fix) |
| 2.9 | Camera filters (marker_2 + yaw-only, 0.5 s median) | F4 camera | No change (already matches GT in 37–38/40 sim runs) | Moved container 40/40, 20/20 | Not needed |
| 2.10 | Per-run diagnosis of real F4 from pose stability after the place | F4 real | 6 pass, 7 robot, 4 spec, 1 camera jumps, 2 missing data | – | Rule of thumb; check against videos |

## 3. How the results moved (P/F/U runs)

Paper = the paper's Table IV. Bags = the recorded runs as they are. Round 1 = with 1.1–1.4 and the paper's
AND rule. Round 2 = best Round 2 variant (including the 0.25 s rule from 1.5 for F3).

### Simulation (40 runs)

| Fluent | Check | Paper | Bags | Round 1 | Round 2 | What made the difference |
|---|---|---|---|---|---|---|
| F1 | ground truth (all 3) | 40/0/0 | 40/0/0 | 40/0/0 | 40/0/0 | – |
| F1 | camera (all 3) | 0/0/40 | 0/0/40 | 0/0/40 | **40/0/0** | 2.1 hold |
| F2 | container not dropped | 0/40/0 | 0/40/0 | 0/40/0 | **40/0/0** | 2.2 absorbing rule + marker_2 |
| F3 | measured, instantaneous | 22/18/0 | 22/18/0 | 22/18/0 | **40/0/0** | 1.5 0.25 s rule |
| F3 | other 3 force checks | 40/0/0 | 40/0/0 | 40/0/0 | 40/0/0 | – |
| F4 | GT distance | 36/4/0 | 31/9/0 | 31/9/0 | 31/9/0 · 36/4/0 on the handle · 40/0/0 at 0.46 m† | spec mismatch (2.8) |
| F4 | GT centre | 40/0/0 | 40/0/0 | 40/0/0 | 40/0/0 | – |
| F4 | GT footprint | 35/5/0 | 32/8/0 | 32/8/0 | 32/8/0 · 35/5/0 on the handle | spec mismatch (2.8) |
| F4 | camera distance | 33/4/3 | 33/4/3 | 30/8/2 | 30/8/2 | 1.3 frame fix (now = GT) |
| F4 | camera centre | 37/0/3 | 37/0/3 | 37/0/3 | 37/0/3 | – |
| F4 | camera footprint | 32/5/3 | 32/5/3 | 30/8/2 | 30/8/2 | 1.3 frame fix (now = GT) |

### Real robot (20 runs)

| Fluent | Check | Paper | Bags | Round 1 | Round 2 | What made the difference |
|---|---|---|---|---|---|---|
| F1 | camera distance | 19/1/0 | 19/1/0 | 20/0/0 | 20/0/0 | 1.3 frame fix |
| F1 | camera centre / footprint | 20/0/0 | 20/0/0 | 20/0/0 | 20/0/0 | – |
| F2 | container not dropped | 0/19/1 | 0/0/20 | 0/19/1 | 6/12/2 · 7/12/1 at 0.17 m† | 1.1 gripper frame, then 2.2 |
| F3 | measured, instantaneous | 1/19/0 | 1/19/0 | 1/19/0 | 8/12/0 | 1.5 0.25 s rule |
| F3 | measured, RMS | 3/17/0 | 3/17/0 | 3/17/0 | 8/12/0 | 1.5 |
| F3 | estimated, instantaneous | 1/19/0 | 1/19/0 | 1/19/0 | 11/9/0 | 1.5 |
| F3 | estimated, RMS | 7/13/0 | 7/13/0 | 7/13/0 | 9/11/0 · 15/5/0 at 20 N† | 1.5, then 2.6 |
| F4 | camera distance | 14/5/1 | 14/5/1 | 8/11/1 | 8/11/1 | 1.3 (real centre) |
| F4 | camera centre | 18/1/1 | 18/1/1 | 16/2/2 | 16/2/2 | 1.3 |
| F4 | camera footprint | 14/6/0 | 14/6/0 | 11/8/1 | 11/8/1 | 1.3 |

### Whole test per run (scenario oracle: every fluent must pass)

| Combination | Sim P/F/U: Round 1 → Round 2 | Real P/F/U: Round 1 → Round 2 |
|---|---|---|
| One main check per fluent (F1 centre, F2, F3 est. RMS 15 N, F4 centre) | 0/40/0 → **37/0/3** | 0/20/0 → **1/19/0** |
| All camera and force checks as written | 0/40/0 → 29/9/2 | 0/20/0 → 1/19/0 |
| Main checks + requirement changes (F2 0.17 m, F3 20 N)† | – → 37/0/3 | – → **3/17/0** |

The Round 1 oracle comes from `results/tables.md` §F; the Round 2 oracle from `results/oracle_round2.md`.

## 4. Bottom line

- **Simulation is fixed:** the whole test passes in 37/40 runs, and the 3 Unknowns are runs with no camera view after the place.
- **Real robot is not:** at most 3/20 runs pass. F2 blocks 13–14 of them and cannot be fixed in software. It needs a marker the gripper cannot hide, a second camera, or a different "not dropped" provider.
- **Open items:**
  - Round 2 fixes 2.1 and 2.2 are not in the code and have not been run live.
  - The fake failures may be easier to catch than real ones.
  - The † options need approval.
  - The F4 real diagnosis needs checking against the videos.
