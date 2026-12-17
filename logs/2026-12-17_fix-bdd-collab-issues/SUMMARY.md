# Summary: fixing the problems in "One Test, Two Worlds"

**Overview of all changes and results (Round 1 and Round 2): `CHANGES.md`.**

Date: 2026-12-17. Full chronological record: `LOG.md`. Proposed paper text: `PAPER_CORRECTIONS.md`.
Numbers: `results/tables.md` (corrected tables), `results/table4_recorded.txt`.

## Status per problem

| # | Problem | Root cause found | Status |
|---|---|---|---|
| 1 | F2 fails 40/40 sim, 19/20 real | (a) Real robot never published the gripper frame to TF, so all real F2 was Unknown online. (b) Perception stamped marker poses with the processing time, and the 2 Hz object node re-stamped poses up to 0.5 s old as "now". (c) Remaining ArUco errors: the handle marker is hidden by the fingers; the back marker flips in ~5% of samples. (d) The real robot grasps 0.05 m off the handle, while F2 uses an absolute 0.12 m limit. | (a) **Fixed in code** (real .robmot publishes `g_pinch` to TF; generated and compiled, not run on the robot). (b) **Fixed in code** (capture/source stamps, 20 Hz, no duplicate TF); verified live: true pose age is 0.36 s, which the old stamps hid as 0.04 s. (c) and (d) **Not fixable in software**: two attempts failed (Step 13). F2 still fails or is unknown; GT shows the container was never dropped. Needs a design decision: marker placement, threshold, or a different provider. |
| 2 | RQ3: temporally incompatible evidence silently dropped | `LinearDistanceEvaluator.report_mismatched_time = False` | **Fixed in code** (now Unknown by default; duplicate re-deliveries ignored). Tests updated and pass. |
| 3 | One sample among thousands decides the run | Kleene AND over every sample (`trin_policy_and`) | **Fixed as an option**: `make_trin_policy_persistent` in bdd-dsl, plus ROS params `fluent_reduction` / `min_violation_duration` in bdd_coordination_node. The default stays the paper's AND, on purpose (changing what a verdict means is the authors' call). Both reductions are reported. |
| 4 | F3 limit 15 N vs 10 N trigger | Human guidance itself exceeds 15 N (real force p95 11–13 N, max ~21 N) | **Documented with a sensitivity table**, not changed: the limit is a requirements decision. |
| 5 | F4 fails in sim with ground truth | Place target = gripper/handle, criterion = container centre (0.12 m apart); E1.1's 0.30 m < the sampled region (targets up to 0.46 m from the centre). Concentrated in near_left. | **Documented**, not changed: needs a decision on the target frame or threshold. |
| 6a | ArUco "container" was the handle (new finding) | Perception configs mapped `collab-scn:drawer` to the frame `drawer_handle` | **Fixed in config** (new `drawer_root` frame in sim and real configs). Offsets validated against GT (1.95 cm, same as the handle mapping); container centre now agrees with GT to **4.4 mm** offline and 0.394 = 0.394 m live. |
| 6b | Table IV rows not reproducible | Real F2 row was not what ran online; F4 GT rows differ from the shipped runs | **Documented** in PAPER_CORRECTIONS.md §1. |
| 6c | Oracle(s) never reported | — | **Computed**: every run fails or is unknown in every variant (tables.md §F). |
| 6d | Run selection undisclosed | far_right run had 0 `/bdd/status` messages and was replaced the next day; 4 wrist-pull runs were also re-recorded the next day | **Documented** (PAPER_CORRECTIONS.md §10). |
| 6e | Typos | — | Listed (PAPER_CORRECTIONS.md §11). No LaTeX source to edit. |

## Step 16 follow-up (offline only, each fix checked against an injected-failure control)

| Fluent | Fix tried | Result | Control |
|---|---|---|---|
| F1 ArUco sim | hold the last pose (≤ 2 s) while the gripper stays > 0.20 m away | **0/0/40 → 40/0/0**, real 20/0/0, agrees with GT 40/40 | moved container caught 40/40, 20/20 |
| F2 sim | "drop is absorbing" reduction (ABS) + marker_2 only, or window +2 s | **0/40 → 40/0/0**, matches GT | 80/80 injected drops caught (incl. late) |
| F2 real | ABS, marker_2, lag compensation, tilt gate, median, 0.17 m | **not fixed**: best 6–7/12/1–2 | rotation-free variant passed real 19/0/1 but **failed** the drop control → rejected |
| F3 | limit/reduction options vs the 5 wrist-pull runs | estimated wrench catches wrist pulls 5/5 in every option; est. RMS 20 N PERS: real 15/5, sim 40/0 (needs approval) | wrist-pull runs |
| F3 | "violation only if the robot does not yield" | robot moves at 0.13 m/s median under > 15 N; real 20/0 (PERS), but wrist pulls then pass: changes the requirement | stiff robot caught 16/16 |
| F4 GT | judge the handle frame | **reproduces the paper's 36/4 and 35/5 exactly** → explains the irreproducible Table IV rows | – |
| F4 real | per-run diagnosis from pose stability | 6 pass, 7 robot, 4 spec (E1.1 only), 1 test, 2 partial | moved container caught 20/20; not checked against labels |

No source code changed in step 16. Details: `LOG.md` step 16, `results/followup.md`.

## Files changed (all on local branch `fix/paper-issues`, uncommitted, nothing pushed)

| Repo | File | Change |
|---|---|---|
| aruco_perception | `aruco_perception/detect_objects_node.py` | Marker TF stamped with the image capture time |
| aruco_perception | `aruco_perception/object_pose_node.py` | Object pose and TF keep the source marker stamp; array header = oldest source stamp; no repeated TF; `rate_hz` 2 → 20 |
| aruco_perception | `config/table_setup.yml` | New `drawer_root` frame; `drawer_obj` uses it (real) |
| aruco_perception | `test/test_utils.py` | Dynamic-object test updated to the new contract (it failed before, now passes) |
| bdd_collab_bhv_cpp | `models/collab/markers.yml`, `config/collab_sim_perception.yml` | `drawer_root` frame (sim), regenerated with the package's generator |
| bdd_collab_bhv_cpp | `models/collab_icra/collab_icra_real.robmot` | `g_pinch` also published to `/tf` |
| bdd-dsl | `src/bdd_dsl/models/observation.py` | Mismatch → Unknown; ignore re-delivered samples; `make_trin_policy_persistent` |
| bdd-dsl | `tests/test_bdd_exec.py` | Updated one test, added one |
| bdd_exec_ros2 | `executables/bdd_coordination_node.py` | `fluent_reduction` / `min_violation_duration` parameters |

Patches: `diffs/*.diff`. To undo everything: `git -C ~/ws/src/<repo> switch grc-2026-09-07` and
`git -C ~/ws/src/<repo> stash` (or discard). Then rebuild with `colcon build --packages-select
aruco_perception bdd_exec_ros2 bdd_collab_bhv_cpp --cmake-clean-cache`.

Tests after the changes:
- bdd-dsl: 23/23 pass.
- bdd_exec_ros2: 58 pass; 2 failures that are also there without my changes (mypy, a tf_provider test). The web visualizer test was skipped (aiohttp is not installed).
- aruco_perception: 11 pass; 1 failure that is also there without my changes (table geometry).

## Shortcomings of this work (read before using the results)

1. **The real-robot fixes are untested on the robot.** The real model only generates and compiles.
2. **Only one live sim run with the fixed code.** It ran on a loaded machine (21% control-cycle
   overruns, your own BDD launch still running). A full 40-run sim re-recording was not done.
3. **The offline re-evaluation is an emulation.** The images were not recorded, so container poses
   were rebuilt from the recorded marker TFs. Those still carry the old processing-time stamps
   (~60 ms latency left in), and the 20 Hz object node and 0.5 s age limit are emulated. A live
   system with the fixes will differ somewhat.
4. **F2 is not fixed.** No software change made it pass while ground truth says it should. Two
   attempts (an outlier gate; a rigid-attachment evaluator) are documented as failures.
5. **F3 limit, F4 target frame and E1.1 threshold were deliberately not changed.** They are
   requirement decisions; only data for deciding them is provided.
6. **The real F2 Table IV discrepancy is reported, not explained** (the F4 GT rows are explained in step 16). I could not find the
   evaluation that produced the paper's real F2 numbers.
7. **The persistent reduction's 0.25 s is an arbitrary choice** (it matches the RMS window). It was
   not tuned; other values would give other numbers.
8. **The "primary clause" selection for the oracle in tables.md §F is mine, not the paper's.**
9. **The motion-spec post-run step fails** ("runtime.ttl missing", REC SHACL). This looks pre-existing
   (no earlier run has `runtime/`), but I did not investigate it.
10. **Side effect of the earlier session:** the numpy 1.26.4 pin requires `--cmake-clean-cache` once
    for packages with Python message bindings.
11. **The live validation run was written into your generation folder**
    (`generation/collab_icra_sim_near_left/20261217T102106704080Z/runs/run-20261217T135845614506Z`).
    Delete it if you don't want it there.
