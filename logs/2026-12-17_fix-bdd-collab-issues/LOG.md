# Log: fixing the problems found in "One Test, Two Worlds" (nguyen2026_bdd_collab.pdf)

Started 2026-12-17 14:25 CET (from `date`). Steps 1-8 were logged with estimated clock times that ran ahead of the real clock; they were replaced by step numbers. From step 10 on, each step carries a real `date` timestamp. Everything done for this step is recorded here in order:
what was checked, what was concluded, what was edited, what failed, and what could not be fixed.

Layout of this folder:
- `LOG.md`: this chronological log
- `scripts/`: every analysis or re-evaluation script written for this step
- `results/`: raw outputs (CSV/JSON/text) produced by those scripts
- `diffs/`: patches of every source edit made in ~/ws/src
- `SUMMARY.md`: final conclusions, fixes and remaining shortcomings (written at the end)

Ground rules followed:
- The dataset in ~/2026-bdd_collab is read-only input; nothing in it is modified.
- Source edits go on a new local branch `fix/paper-issues` in each repo touched; nothing is pushed.
- The real-robot runs cannot be re-recorded. Fixes for them are applied by re-evaluating the recorded bags offline.

## Problems to address (from the review of the paper)
1. F2 "container not dropped": 0/40 sim, 0/20 real pass.
2. RQ3 contradiction: temporally incompatible F2 pairs are silently dropped, not reported Unknown.
3. Run-level reduction: one false/unknown sample among thousands decides the run.
4. F3 compliance limit (15 N) is close to the interaction trigger (10 N) -> real runs almost always fail.
5. F4 fails in sim even with ground-truth poses (36/4, 35/5).
6. Reporting gaps: no Oracle(s) verdict, run selection (broken_fr) not disclosed, no ArUco-vs-ground-truth comparison, typos.

## Chronological log

### Step 1: Setup and code reading
- Created this folder.
- Located the code paths involved:
  - Evaluators: `~/ws/src/bdd_exec_ros2/bdd_exec_ros2/observation.py` (wrench, RMS, planar containment) and `configured_evaluators/icra.py` (limits: `_COMPLIANCE_LIMIT_N = 1.5 * 10 N = 15 N`, tray footprint 0.24 x 0.20 m, margin 0.05 m).
  - Linear distance evaluator (F2, and F1/F4 "distance" variants): `~/ws/src/bdd-dsl/src/bdd_dsl/models/observation.py`, class `LinearDistanceEvaluator`.
  - Run-level reduction `trin_policy_and` is in the same file.
  - Observation spec: `~/ws/src/bdd_collab_bhv_cpp/models/collab_icra/collab_icra.bddx`.
- Code facts relevant to the problems:
  - F2 = distance between TF frames `drawer_handle` (container, from ArUco perception) and `g_pinch` (gripper, from the controller's FK), threshold `< 0.12 m`, `max time offset 0.1 s`, TF sampled at 20 Hz in `base_link`.
  - `LinearDistanceEvaluator` has `report_mismatched_time: bool = False`. When the two inputs are more than 0.1 s apart it returns `None`, and the sample is dropped, not reported. This confirms problem 2 in code.
  - `trin_policy_and` reduces all samples with Kleene AND, so a single F sample fails the run. This confirms problem 3.

### Step 2: Extracting the recorded verdicts from all 65 bags
- Script: `scripts/probe_run.py` (one-run probe), `scripts/extract_status.py` (all runs).
- Output: `results/status/*.json`: events, TF child frames, and every per-clause trinary (stamp, value, reason) from the last `/bdd/status` message of each bag.
- Note: `python3 -I` drops PYTHONPATH and cannot import rosbag2_py; all scripts are run with `python3 -P` from /tmp instead (still no script-dir import).
- Probe of a real run showed: the real bags contain **no `g_pinch` TF frame at all** (only `drawer_handle`, `marker_1/2`, camera frames). The controller's FK frames were not published to /tf on the real robot (or not recorded).

### Step 3: Recomputing Table IV from the recorded data (`scripts/table4_recorded.py` -> `results/table4_recorded.txt`)
Result vs the paper's Table IV:
| Policy | Recorded sim | Paper sim | Recorded real | Paper real |
|---|---|---|---|---|
| F2 P2.1/E2.1 | 0/40/0/0, n=57 | 0/40/0/0, n=57 | **0/0/20/0, n=496** | **0/19/1/0, n=226** |
| F4 P1.1/E1.1 (gt distance) | **31/9/0/0** | **36/4/0/0** | - | - |
| F4 P1.1/E1.3 (gt footprint) | **32/8/0/0** | **35/5/0/0** | - | - |
| all other rows | match | | match | |

Conclusions:
- **The F2 real-robot row in the paper is not what the system recorded.** Online, every real F2 evaluation was Unknown ("expected 2 inputs"), because `g_pinch` was never on /tf. The paper's 0/19/1 (n=226) must come from some other evaluation (probably an offline re-run with a different gripper pose source) that is not in the dataset or documented.
- **The F4 ground-truth rows do not match** the recorded sim runs (9 vs 4 and 8 vs 5 failures). Either the paper used other sim runs, or a different evaluation. Not reproducible from the dataset as shipped.
- All other 13 rows match exactly, so the extraction and reduction are correct.

### Step 4: F2 root cause, part 1: the real robot never published the gripper frame
- Tally of the recorded F2 reasons (`results/status`):
  - real: 9700 evaluations, **all** Unknown "linear distance expected 2 inputs"; `g_pinch` appears in /tf in 0 of 20 real runs.
  - sim: 1188 True, 179 False, 936 Unknown; `g_pinch` is on /tf in 40 of 40 runs.
- Cause, from the run sources (`source/collab_icra_real.robmot` vs `collab_icra_sim_*.robmot`):
  - sim execution model: `publish at 100.0 Hz to <ros.publishers.ee-tf> with <shared.world.pose-ee-base>` (topic `/tf`, so frame `g_pinch` exists);
  - real execution model: `publish at 100.0 Hz to <ros.publishers.ee-pose> with <shared.world.pose-ee-base>` (topic `/ee_pose`, PoseStamped). No /tf.
  - `pose-ee-base` is `g_pinch` wrt `base_link` in both. The data is there in the real bags (`/ee_pose`), but the observation spec (`ee-position-tf` via the TF provider) cannot see it.
- **Conclusion:** this is an execution-model binding bug. It also contradicts the RQ1 claim that the same observation specification worked in both settings: for F2 it did not work on the real robot at all.

### Step 5: F2 root cause, part 2: why sim F2 fails (`scripts/f2_analysis.py` -> `results/f2_analysis.jsonl`)
Method, per run inside [E_PICK_END, E_PLACE_START]: take each `drawer_handle` TF sample; interpolate the gripper position (sim: TF `g_pinch`; real: `/ee_pose`) to the same stamp. No 0.1 s pairing rule is applied. Then: distance distribution; a lag scan (gripper shifted by -1.0..+0.5 s) to see if the handle pose is late; the distance in the first 2 s after the pick; and, in sim, ArUco vs ground truth.
Findings (all 65 runs):
- Sim: the median handle-gripper distance is **0.03 m** in every run. There is no static offset; the geometry is right.
- But the p95 is 0.10-0.42 m, and **4-22% of samples are >= 0.12 m** in every sim run, so the Kleene AND fails every run.
- In the first 2 s after the pick, the median distance is **0.10-0.14 m** (vs 0.03 overall): the handle pose is stale right after the grasp.
- The lag scan for the bad runs is best at **-0.5 to -1.0 s**: the published handle pose matches where the gripper was 0.5-1 s *earlier*.
- **Conclusion:** the F2 failures are **stale perception poses stamped with the current time**, not random ArUco "jumps" as the paper says.

### Step 6: Perception code confirms the stale-stamp mechanism (`~/ws/src/aruco_perception`)
- `detect_objects_node.py` `image_callback`: the marker TF is stamped `self.get_clock().now()` at processing time, not with the image capture stamp `msg.header.stamp`.
- `object_pose_node.py`:
  - it runs a **2 Hz** timer (`rate_hz` default 2.0);
  - it takes the latest marker TF if it is at most `max_tf_age` = **0.5 s** old;
  - it stamps the object pose and the `drawer_handle` TF with **now**.
  - So a handle pose up to ~0.5 s (+ processing latency, + up to 0.5 s timer phase) old is published as current. While the container moves at ~0.2 m/s that is 0.1-0.2 m, which is more than the 0.12 m threshold.
- This also explains the sparse F2 evaluations (sim median n=57). There is one fresh handle stamp per 0.5 s; every 20 Hz TF sample in between pairs a fresh `g_pinch` with an old `drawer_handle` stamp, so its offset is > 0.1 s and it is silently dropped (`report_mismatched_time=False`).

### Step 7: Second geometry bug: the ArUco "container" pose is the HANDLE, not the container
- `scripts/gt_vs_aruco_static.py`: with the scene static (before the pick, after the place), the ArUco `drawer` pose minus the GT `drawer` pose = **(0.00, -0.12 to -0.14, +0.04) m in the drawer frame**. The workspaces match GT exactly.
- The scene model `models/collab/collab.scenex` puts `drawer-handle` at (0, -0.12, 0.04) wrt `drawer-root`. The tray is 0.24 x 0.20, so `drawer-root` is the geometric centre.
- `config/collab_sim_perception.yml` defines `drawer_obj: frame: drawer_handle, iri: collab-scn:drawer`. The **container detection is published at the handle frame.**
- **Conclusion:** every ArUco-based F1/F4 evaluator (P1.2 rows) measured the handle position, 0.12 m off the container centre. The GT (P1.1) rows measured the real centre. The P1.1-vs-P1.2 differences in Table IV are therefore partly a frame mismatch, not "observation sensitivity" (RQ2). The paper never compares P1.2 against P1.1, so this went unnoticed.

### Step 8: F4 ground-truth failures in sim
- Per-scenario breakdown of recorded F4 verdicts: the GT failures are almost all in **near_left**: 8/10 fail center-distance (distances 0.30-0.415 m), 6/10 fail footprint. far_right and near_right are 10/10 pass.
- Sampling regions (`collab.scenex`, `place-xy-*`): the quadrants span x in [-0.105, 0.695] and y in [0.50, 0.80] in `table_anchor`. The robot-ws centre (`table_top`) is at (0.295, 0.725). A valid near-left target can be up to 0.46 m from the centre, so **E1.1's "< 0.30 m from the workspace centre" rejects targets the test itself samples.**
- The place motion drives **`g_pinch` (the handle)** to the sampled spot (`from <gripper.g_base.g_pinch> to <place_spot_...>`), so the container centre ends up 0.12 m from the target, in a direction set by the tray yaw. For near_left that pushes it away from the workspace centre. The ArUco (handle-based) F4 failed less for exactly this reason.
- **Conclusion:** the F4 GT failures are a specification inconsistency (target = gripper/handle; criterion = container centre; E1.1 threshold < sampled region), not a placement error.

### Step 9: Run selection: broken_fr vs the final real dataset
- Compared `bdd_collab_real-broken_fr/dataset` (an earlier export) with `bdd_collab_real`:
  - far_left, near_left, near_right: identical run ids.
  - far_right: `run-20260907T155613209730Z` is only in broken_fr. The final set replaces it with `run-20260908T091527531133Z`, recorded **the next morning**.
  - wrist_pull: broken_fr has 1 run plus a nested `archive.tar.gz`. The final set has that run plus **4 runs from 2026-09-08**.
- The dropped run: the robot completed (console: S_DONE, frame log complete). But the bag has **0 `/bdd/status` messages and only 6 of 7 events**: the BDD evaluator side failed to record. Exclusion has a valid technical reason, but the paper does not disclose it, nor that 5 of 25 real runs were recorded a day later.
- The replacement far_right run (`...091527`) is the one with **0 container-handle samples during transport** (`f2_analysis`). It is the "container slipped" unknown case the paper describes.

### Step 10 (14:43): Code fixes, part 1 (perception, perception config, real execution model)
New branch `fix/paper-issues` created in aruco_perception, bdd-dsl, bdd_exec_ros2, bdd_collab_bhv_cpp (from the pinned `grc-2026-09-07` commits; all four were clean).

**aruco_perception** (`diffs/aruco_perception.diff`):
- `detect_objects_node.py`: the marker TF is now stamped with the **image capture stamp** `msg.header.stamp` instead of processing-time `now`.
- `object_pose_node.py`:
  - A marker-derived object pose (Detection3D and TF) keeps the **stamp of the marker observation it came from**, instead of `now`.
  - The Detection3DArray header gets the oldest such stamp. The `header_stamp` time extractor reads that header, so a stale pose is now visibly stale.
  - Marker-derived TF frames are broadcast only once per marker observation: TF rejects repeated stamps, and a repeat is not new evidence. This also removes the duplicate `drawer_handle` TF samples (two objects shared the frame; dt=0 in the analysis).
  - `rate_hz` default raised from **2.0 to 20.0 Hz**, so objects are reported at the TF provider's 20 Hz instead of every 0.5 s.
- `config/table_setup.yml` (real): new frame `drawer_root` (container centre) and `drawer_obj` now uses it.
- Unit tests: `test_utils.py` has 2 failures **both before and after** the edit (checked with git stash): a KeyError 'upright' and a robot-table translation assertion. They are pre-existing and unrelated, and the tests import the *installed* package, not src, so they do not exercise the edit until a rebuild.

**bdd_collab_bhv_cpp** (`diffs/bdd_collab_bhv_cpp.diff`):
- `models/collab/markers.yml`: new `drawer_root` frame; `drawer_obj` -> `drawer_root`.
  - Offsets derived in `scripts/derive_drawer_root_offsets.py`.
  - **Validated** against sim ground truth in `scripts/validate_root_offsets.py` -> `results/validate_root_offsets.jsonl`: median error **1.95 cm**, identical to the existing handle mapping's error, so the derivation adds no error.
  - That validation also showed static-scene outliers of up to 0.6 m: real ArUco pose flips exist, rarely.
- `config/collab_sim_perception.yml`: regenerated with the package's own generator (`ros2 run aruco_perception gen_sim_markers`, output in scratch, then copied). The diff is exactly the new frame plus the drawer_obj change. Asset files were not touched.
- The controller is unaffected: it subscribes to the handle by its own IRI (`drawer-handle`), not `collab-scn:drawer`.
- `models/collab_icra/collab_icra_real.robmot`: added publisher `ee-tf` on `/tf` with `pose-ee-base` (= `g_pinch` wrt `base_link`) at 100 Hz, as in the sim models. `/ee_pose` is kept.
  - **Verified:** `motion-spec gen` + `motion-spec build` of the real model succeed (generation in scratch, not in ~/ws/generation), and the generated `main.cpp` creates the `/tf` publisher.
  - **Not verified:** running it, which needs the physical robot.

### Step 11 (14:47): Code fixes, part 2 (evaluator semantics, run reduction), build and tests
**bdd-dsl** (`diffs/bdd-dsl.diff`), `src/bdd_dsl/models/observation.py`:
- `LinearDistanceEvaluator.report_mismatched_time` now defaults to **True**: inputs more than `max time offset` apart give **Unknown** ("input time offset ... is more than ..."), instead of being silently dropped. This makes the code do what the paper's introduction and RQ3 claim. The old behaviour is still available by setting it False.
- `LinearDistanceEvaluator`: if a provider re-delivers samples with the same stamps as last time, it returns None ("no new samples"). Without this, the new Unknown default would turn every repeated TF lookup of a stale frame into another Unknown: the same evidence counted many times.
- New `make_trin_policy_persistent(min_duration)`: a run-level reduction where a fluent is False only if it is **continuously** False for >= min_duration, otherwise Unknown if continuously Unknown for >= min_duration, otherwise True. With min_duration 0 it equals Kleene AND for False. `trin_policy_and` is unchanged.
- Tests: updated `test_linear_distance_can_report_mismatched_sample_times_as_unknown` to the new default and dedup; added `test_persistent_trinary_policy_ignores_short_violations`. **23/23 pass.**

**bdd_exec_ros2** (`diffs/bdd_exec_ros2.diff`), `executables/bdd_coordination_node.py`:
- New ROS parameters `fluent_reduction` ("and" | "persistent", **default "and"**) and `min_violation_duration` (default 0.25 s).
- The default is deliberately left as the paper's Kleene AND. Changing what a verdict *means* is the authors' decision; the new reduction is opt-in, and the offline results below report both.
- Tests: 58 pass, 2 fail: `test_mypy` (pre-existing type errors in other files) and `test_tf_provider::test_provider_omits_stale_transform` (pre-existing TypeError). Both also fail on the unmodified code (checked with git stash).
  - A first version broke 3 coordination-node tests that build the node with `__new__`; fixed with a class-level default.
  - `test_web_visualizer.py` needs `aiohttp`, which is not installed; it was skipped, not fixed.

**Build:** `colcon build --packages-select aruco_perception bdd_exec_ros2 bdd_collab_bhv_cpp` **failed** at first: `numpy/ndarrayobject.h` not found.
- Cause: the CMake cache still pointed at numpy 2.x's `numpy/_core/include`. In the previous session I pinned the venv to numpy 1.26.4, whose headers are in `numpy/core/include`.
- So this is a side effect of my earlier pin: **any package with Python message bindings will need `--cmake-clean-cache` once.**
- Rebuilt with `--cmake-clean-cache`: all 3 finished.

**aruco_perception tests after the rebuild:**
- `test_dynamic_object_is_published_as_detection_and_tf` was failing before (KeyError 'upright'). Updated it to the new contract: the pose returns with its source stamp; the TF and detection carry the marker stamp; no duplicate TF on an unchanged observation. **Now passes.**
- `test_collab_model_frames_resolve_in_the_configured_reference_frame` still fails, as before my changes: the scene model's table pose no longer matches the hard-coded expectation. Unrelated, not touched.
- Result: 11 pass, 1 pre-existing failure.

### Step 12 (14:58): Offline re-evaluation of all 65 runs with the fixes (`scripts/reeval.py`, `scripts/make_tables.py` -> `results/reeval/*.json`, `results/tables.md`)
The live fixes cannot be applied to recorded runs (the images were not recorded), so they are emulated from raw bag data:
- **Container centre and handle:** composed from the recorded `marker_1`/`marker_2` TFs with the new `drawer_root` offsets and the existing handle offsets. Each sample keeps its marker's own stamp.
- **Fixed object node:** a 20 Hz tick reports the newest marker pose if it is <= 0.5 s old, else "no container" (Unknown).
- **Gripper:** sim TF `g_pinch`; real `/ee_pose`.
- **F2:** a 20 Hz TF-provider tick with the new bdd-dsl semantics (mismatch > 0.1 s -> Unknown; re-delivered samples skipped).
- **F1/F4 evaluators:** the installed `icra.py` objects, so the parameters are the paper's.
- **F3:** re-thresholded from the force norms recorded in the `/bdd/status` reasons.
- **Both run reductions:** Kleene AND (the paper's) and the new persistent reduction (0.25 s), using the patched bdd-dsl functions themselves.
- Table A of `results/tables.md` reproduces `results/table4_recorded.txt` exactly, which checks the pipeline.

**Limitation of the emulation:** the bag's marker TFs carry *processing-time* stamps (the old code), so the ~60 ms processing latency is still in them (measured median lag -0.06 s, p10 -0.26 s). Markers come at the recorded detection rate, not a guaranteed 20 Hz. A live run with the fixed code would be somewhat better than this emulation.

Results (full tables in `results/tables.md`):
- **ArUco container-centre accuracy (sim, after the place, vs GT):** **4.4 mm** median (max 8.2 mm), was **~130 mm** with the handle frame. The frame bug is fixed.
- **F1 ArUco:**
  - real 20/20 pass on all three evaluators (was 19/1 on distance);
  - sim still 0/0/40 Unknown: the arm really does occlude the marker before the pick. That is correct behaviour (RQ3), not a bug, and it is unchanged by any fix.
- **F4 ArUco centre (now really the container centre):**
  - sim: distance 30/8/2, centre 37/0/3, footprint 30/8/2. These now agree with GT (31/9, 40/0, 32/8); the remaining differences are the 2-3 Unknown runs.
  - real: distance 8/11/1, centre 16/2/2, footprint 11/8/1. **Worse than the paper's numbers**: the paper's real F4 rows judged the handle position, which is where the robot places to. Measured at the true container centre, many real placements fail E1.1/E1.3.
- **F4 GT in sim** still fails 9 (distance) and 8 (footprint), as found in Step 8. This is a specification inconsistency that no observation fix can remove (see Step 13).
- **F2:**
  - real: with the gripper finally available, E2.1 gives **0/19/1** (n=506). That is the paper's 0/19/1 row: the paper's real F2 numbers must have come from this kind of offline re-evaluation with `/ee_pose`, which is not stated.
  - sim still 0/40 under AND, and 0/10/30 under the persistent reduction.
  - The **GT reference** (true container handle vs gripper) is **40/40 pass**, with a constant 0.024 m: the container was never dropped.
- **F3:** at 15 N the real runs mostly fail under both reductions.
  - Persistent reduction: real 8-11/20 pass vs 1-7/20 under AND; sim 40/40 for every provider/evaluator (was 22/18 for measured-instantaneous).
  - Force distribution (table E): real-robot p95 is 11-13 N and the per-run max ~21 N, so the human guidance itself crosses 15 N.
- **Oracle(s) per scenario** (never reported in the paper): **every run fails or is unknown in every variant** (table F). As recorded with all 17 clauses: 0/40 sim, 0/20 real pass.

### Step 13 (14:58): Why F2 still fails after the fixes, and two attempts that did not fix it
- `scripts/f2_false_breakdown.py` -> `results/f2_false_breakdown_sim.json` (10 sim runs), during transport:
  - `marker_1` (on the handle wall, under the gripper): 77 samples, **36%** >= 0.12 m from the gripper, GT error median **7.6 cm**. It is partly hidden by the fingers.
  - `marker_2` (back wall): 1068 samples, GT error median **0.9 cm**, but p95 **33 cm**: about 5% pose flips (planar pose ambiguity).
  - Processing latency is small (median 60 ms), so after the stamp fix the remaining false samples are **genuine ArUco pose errors**. The paper's "jumps" explanation is right for this remainder; the dominant failure mode in the first seconds after the pick was the stale stamp.
- **Attempt 1, a causal outlier gate** on marker-derived poses (reject a sample > 0.06 m + 0.5 m/s * dt from the median of the last 5 accepted; reset after 3 rejections; uses only past container poses, never the gripper, to avoid circularity):
  - it removed ~70% of the false sim F2 samples;
  - **but it changed no run verdict** (sim AND 0/39/1, PERS 0/6/34; real unchanged).
  - **Not added** to the perception code: it adds complexity without changing any result.
- **Attempt 2, a "rigid attachment" evaluator E2.2** (handle position in the gripper frame must stay within 0.05 m of its value in the first 1 s after the grasp, independent of the real robot's deliberate 0.05 m grasp offset):
  - **failed**: deviations had a median of 6-8 cm even in sim, where GT proves the container is rigidly held. The reference taken in the first second is itself corrupted by `marker_1` under the fingers.
  - **Not added** to the code; kept in `reeval.py` only, marked as a failed experiment.
- Real-robot specifics: the real execution model grasps **0.05 m off** the detected handle (`grasp-offset 0.05 m`) and uses `grasp-reach -0.020 m` vs sim `+0.005 m`. So the absolute 0.12 m threshold of E2.1 leaves only ~6 cm for every real estimation error.
- **Conclusion: F2 with ArUco evidence cannot be fixed in software.** What would fix it:
  1. a marker the gripper cannot hide during transport, e.g. on the top face or a third wall;
  2. a threshold that accounts for the execution-specific grasp offset plus the measured estimation error;
  3. or a different provider (gripper-width/contact based) for "not dropped".

  All three are design or measurement decisions for the authors.

### Step 14 (15:02): Live validation: one simulated run with the fixed code (`live_validation/`)
- **Setup:** a BDD launch started at 11:22 from your terminal (pts/3, pids 114707/114713/114715) was still running. It is not mine, so I did **not** stop it. To avoid any interference I ran the validation on a separate ROS domain (`ROS_DOMAIN_ID=77`).
- **Commands:**
  - `VARIANT=near_left ./run-collab-icra.sh rerun .../generation/collab_icra_sim_near_left/20261217T102106704080Z`. The sim model is unchanged by the fixes, so the existing build was reused.
  - `./run-collab-icra.sh bdd`, then the trigger.
  - Logs: `live_validation/sim.log`, `live_validation/bdd.log`.
  - Run folder: `~/ws/generation/collab_icra_sim_near_left/20261217T102106704080Z/runs/run-20261217T135845614506Z`.
  - My BDD process was stopped afterwards (task stop); the sim process ended by itself.
- **Behaviour:** completed (S_DONE, "Result received ... TRUE"). The controller works with the re-stamped perception and the 20 Hz object node.
- **Post-run failure, not caused by the fixes:** `motion-spec run` exited 1 *after* the run: "provenance consolidation failed: runtime/runtime.ttl missing", then the REC SHACL validation failed (35 results).
  - The bag, frame log, videos, manifest and rec.ld.json were all written.
  - All earlier runs in this workspace (including the one verified in the previous session and your 11:22 run) also have no `runtime/` directory, which points to a pre-existing issue in the pinned motion-spec.
  - **Not investigated further; not fixed.**
- Verified in the live bag (`live_validation/probe_live_run.txt`, `f4_live_compare.txt`):
  - The new `drawer_root` TF frame is published.
  - **F4 ArUco distance 0.394 m == GT 0.394 m**; F1 ArUco 0.121-0.165 m vs GT 0.150 m (before the pick, partly occluded). The container-centre fix works live.
  - **Honest perception latency, measured** (`scripts/tf_stamp_check.py`), as sim clock minus stamp:

    | | marker_1 | marker_2 | drawer_handle (object node) |
    |---|---|---|---|
    | fixed code (capture stamps) | 0.19 s | 0.17 s | 0.36 s (median) |
    | your 11:22 run (old code) | 0.08 s | 0.06 s | 0.04 s |

    **The old code under-reported the age of the container pose by roughly 0.15-0.3 s.** That is exactly the staleness that made F2 false.
  - F2 is now **Unknown** (233 x "expected 2 inputs, received 1", i.e. no fresh container pose), not false or silently dropped. This is the RQ3 behaviour the paper describes. Your old-code run of the same generation also had F2 mostly Unknown (23 of 29), so the container is simply not visible for long stretches of this transport (one gap of 9.7 s).
- **Machine load:** 13613 of 63489 control cycles (21%) overran in this run, while your other BDD launch was still running. Your 11:22 run had 20%, the session-1 run 20%. With timing this loaded, perception latency and F2 are affected; a quiet machine should be used for any numbers that go into the paper.
- The ground-truth F4 failure in this run (0.39 m, footprint 51% outside) also happens in your 11:22 old-code run: it comes from this generation's sampled near-left spot (Step 8), not from the fixes.
- **Not done:** a full re-run of all 40 sim scenarios with the fixed code (40+ minutes of exclusive machine time, and the other launch is still running). The real-robot fixes cannot be validated without the robot.

### Step 15 (15:04): Wrap-up
- Wrote `PAPER_CORRECTIONS.md` (11 sections of proposed paper text) and `SUMMARY.md` (status per problem, files changed, how to undo, shortcomings).
- Saved final patches to `diffs/` (aruco_perception 4 files, bdd-dsl 2, bdd_exec_ros2 1, bdd_collab_bhv_cpp 3). Branches are **uncommitted**; nothing was pushed.
- Added `.gitignore` in this folder for `results/status/` and `results/reeval/` (~55 MB, regenerable), so the folder can be committed to the masters repo without bulk.
- Updated Claude's memory: the workspace note (fix branches, the cmake-clean-cache gotcha, ROS_DOMAIN_ID for validation runs) and a new note on this logging convention.
- Not touched: the dataset (~/2026-bdd_collab, read only), ~/old_ws, your running BDD launch (pts/3).

### Step 16 (2026-12-17 20:05–20:17): Follow-up: the "Table IV as cases" fix plan plus extra ideas, each checked against a control
Input: a row-by-row fix plan for Table IV (F1 hold/earlier check, F2 sustained/filtered/later window, F3 RMS + wrist pulls, F4 per-run diagnosis), plus the request to try other fixes too. **All fixes in this step are offline re-evaluations of the recorded runs. No source code was changed in this step.**

Scripts and outputs:
- `scripts/cache_runs.py` → `results/cache/*.pkl` (65 runs, 1 m 46 s; git-ignored, 72 MB). Raw marker, gripper, GT and workspace signals read once from the bags.
- `scripts/followup_experiments.py` → `results/followup.md` (all tables) and `results/followup_per_run.json` (per-run verdicts). Runtime ~45 s.
- Diagnostics: `scripts/f2err.py` (F2 error vs lag), `scripts/f2dbg.py` (late-drop travel, real lag), `scripts/f2real.py` (real F2 per run). Their output is quoted below.

**Controls added.** A fix only counts if it still catches a real failure:
- F1/F4 "moved": every marker pose is shifted 1.0 m away from the workspace and must give F. A first try used a 0.6 m shift in +y. That was **too weak**: the shifted container was still inside the robot workspace for E1.2 in 5 sim runs. Replaced.
- F2 "drop": the container is left behind (marker poses × G(t_d)·G(t)⁻¹, which keeps the recorded noise and visibility) at 50 % of the transport and at a "late" time. A first late drop at 85 % was **too weak**: the gripper then travels only 0.12–0.19 m in sim (median 0.14 m), barely past the 0.12 m limit. It was replaced by "the last moment from which the gripper still ends ≥ 0.30 m away".
- F3: the 5 wrist-pull runs, where the pulls are deliberate, plus a synthetic "stiff robot" for the yield idea.

#### F1: fixed by "hold the last pose while nobody touches the container"
- Cause, now measured: in sim the marker is last seen **1.04–1.73 s before E_PICK_START** (all 40 runs), and the F1 window is the last 2 s. The gripper is still **0.27–0.39 m** from the marker at that moment, so the container is not touched yet.
- **Hold:** when no fresh pose exists, re-use the last pose (≤ 2 s old) only while the gripper has stayed > 0.20 m from the container since then.
  - Sim 0/0/40 → **40/0/0** (all three evaluators, AND and PERS).
  - Real stays 20/0/0.
  - Moved control caught 40/40 sim and 20/20 real.
  - Agrees with GT in **40/40** sim runs.
- Earlier window [ps−3.5, ps−1.5] without hold: 36/0/4 (AND). Weaker than hold.
- Not in the code yet. In the live object node it needs the gripper TF for the contact check.

#### F2: sim fixed by an F2-specific reduction; real not fixed
- Error source (`f2err.py`, sim, transport, against GT):
  - **marker_1 is biased in 298/299 samples** (median 9.4 cm). It is a constant offset, not lag: the best time shift does not reduce it. The fingers hide part of the marker.
  - marker_2 is accurate (median 0.9 cm) except **336/4340 samples (7.7 %)** that are about 0.31 m off at any time shift ≤ 1 s (flips). Those samples are tilted more (median 11.2° vs 5.4°).
  - So in sim the remaining F2 errors are **not** timing lag.
- Variants, each with the paper's AND, the 0.25 s PERS, and a new **ABS** ("a drop is absorbing") reduction. ABS gives F if false samples persist ≥ 1 s with no true sample between them, P if ≥ 4 of the last 5 fresh samples are true, else U. A dropped container cannot jump back into the gripper by itself, so isolated false samples are measurement errors, and a visibility gap between two true stretches cannot hide a drop. Full table in `results/followup.md`.

  | Variant | Sim AND / PERS / ABS | Real AND / PERS / ABS | Injected drops caught (sim / real), ABS |
  |---|---|---|---|
  | baseline (step 12 fixes) | 0/40/0 · 0/10/30 · 18/22/0 | 0/19/1 · 0/19/1 · 6/12/2 | 80/80 · 38/40 |
  | marker_2 only | 0/40/0 · 0/7/33 · **40/0/0** | 0/19/1 · 0/19/1 · 6/12/2 | **80/80** · 38/40 |
  | window starts 2 s after pick end | 0/40/0 · 0/7/33 · **40/0/0** | same | **80/80** · 38/40 |
  | upright (yaw-only container) | no gain (it makes the median error worse, 1.7 vs 0.9 cm) | – | – |
  | 0.5 s median of the distance | 23/17/0 (ABS) | 2/16/2 | 80/80 · 38/40 |
  | marker_2 + 10° tilt gate | 40/0/0 (ABS), 0/4/36 (PERS) | 6/11/3 | 80/80 · 36/40 |
  | real lag 0.24 s compensation | no change | no change | – |
  | rotation-free (\|marker_2−gripper\| ≈ 0.22 m) | 40/0/0 (ABS) | **19/0/1** | **FAILS control: 51/80 · 17/40** (late drops 11/40 sim, 0/20 real) → rejected |
  | REQUIREMENT CHANGE 0.17 m | 40/0/0 (ABS) | 7/12/1 | 80/80 · 38/40 |

  The 38/40 real is because the slip run has no container evidence (U) in both injections. The slip run itself stays **U** in every variant, which is correct.
- **Result:**
  - **Sim F2 is fixed** by ABS + (marker_2 only, or the window starting 2 s after the pick). It goes 0/40 → 40/0, matches GT 40/40, and catches all 80 injected drops, including the late ones.
  - **Real F2 is not fixed** by any variant that passes the controls (best 6–7 P / 12 F / 1–2 U). `f2real.py` shows why: 14–63 % of real samples are false, in stretches of **0.4–4.8 s**. The handle position in the gripper frame differs between runs (y from −0.02 to +0.10 m).
  - Per-run lag estimated from the data is median 0.24 s (p10 0.07, p90 0.49). Compensating it changes no verdict.
  - On the real robot only marker_2 is ever visible in transport. Its 0.22 m lever to the handle turns small rotation errors into sustained position errors. Without ground truth it cannot be decided whether the container also shifted in the grasp. The step 13 conclusion stands for real: marker placement, a second camera, or a different provider are needed.

#### F3: wrist-pull controls for the limit and reduction options, plus a "yield" idea
- **The estimated wrench (P3.2) catches the wrist-pull runs 5/5 in every option tested** (15/20/25 N, inst./RMS, AND/PERS).
- The measured FT (P3.1) catches 4/5 at 15 N and loses them at higher limits (25 N RMS: 0/5). That fits the sensor being blind to wrist pulls.
- Candidate for the human-approval report: **estimated RMS, 20 N, PERS: real 15/5/0, sim 40/0/0, wrist pulls 0/5/0 (all caught).** At 15 N (as specified) it is 9/11/0.
- **Extra idea, "a force above the limit counts only if the robot does not yield"** (end-effector speed < 0.02 m/s over 0.2 s):
  - The real arm moves at a median **0.13 m/s** while the estimated force is > 15 N. Only 2.9 % of those samples are < 0.02 m/s. This is evidence that the robot is compliant and the large forces are the human's guidance.
  - Under PERS, real 20/0/0. The stiff control is caught in every run that fails the plain limit (16/16 PERS).
  - **But it changes what F3 means**: the wrist pulls then pass 4/1 under PERS, because the robot yields to them. Reported as a requirement option, not a fix.

#### F4: the paper's irreproducible GT rows are reproduced; real failures diagnosed per run
- **Judging the GT handle instead of the GT container centre gives exactly the paper's Table IV numbers:** E1.1 **36/4/0**, E1.3 **35/5/0** (the dataset's recorded centre-based rows are 31/9 and 32/8). The paper's GT rows were most likely computed on the handle frame, the same frame the ArUco rows used through the `drawer_handle` mapping (step 7). This resolves PAPER_CORRECTIONS §1's F4 rows.
- Spec options (sim GT): centre with 0.46 m → E1.1 40/0. The handle frame → 36/4 and 35/5. Both are requirement changes.
- ArUco variants (marker_2 + upright, 0.5 s median) change nothing. The ArUco rows already agree with GT in 37–38/40 sim runs. The remaining ones are Unknown runs. Moved control caught 40/40 and 20/20.
- **Real per run, without labels** (`results/followup.md`, last table), using the pose spread in the static 2 s after the place:
  - 6 pass.
  - **7 ROBOT** (stable pose, really outside). One of them (far_right 155345) rests on a single sample.
  - **4 SPEC** (only E1.1 fails, at 0.31–0.34 m, inside the region the test samples targets from).
  - **1 TEST** (154437, spread 5.0 cm, borderline).
  - **2 partial evidence** (Unknowns).
  - This is a heuristic, **not checked against your labels**. Please confirm the ROBOT runs from the videos.

#### What was not done in this step
- None of the new fixes (F1 hold, F2 ABS reduction, marker_2-only F2) were put into the source code or run live.
- The injected failures are synthetic. A real drop may also change visibility (the container leaves the camera view), which would give U rather than F.
- The ABS parameters (1 s persistence, 4 of the last 5 samples) and the F1 hold (2 s, 0.20 m) were chosen once and not tuned. Other values give other numbers.

### Step 17 (2026-12-17 20:21): Scenario oracle for the round-2 variants
- Asked for because no one knew yet whether any run passes all four fluents with the step 16 fixes.
- Script `scripts/oracle_round2.py` → `results/oracle_round2.md`. Oracle = Kleene AND over the fluents, per run. B is true in every run, so it changes nothing. Quadrant runs only.
- Clause choices:
  - F1: camera with the 2 s hold.
  - F2: marker_2 only, absorbing reduction (ABS).
  - F3: 0.25 s persistent reduction.
  - F4: camera, fixed container frame.

| Oracle variant | Sim P/F/U | Real P/F/U | Fluents blocking the real runs |
|---|---|---|---|
| A: primary clauses (F1 centre, F2, F3 est. RMS 15 N, F4 centre) | **37/0/3** | **1/19/0** | F2 14, F3 11, F4 4 |
| B: all camera and force clauses as specified | 29/9/2 | 1/19/0 | F2 14, F3 13, F4 13 |
| C: A with the requirement changes (F2 0.17 m, F3 20 N)† | 37/0/3 | **3/17/0** | F2 13, F3 5, F4 4 |

- Sim: the 3 Unknown runs are F4 camera Unknowns (no container pose after the place). The 9 fails in B are the F4 distance/footprint spec mismatch.
- Real: at most 3 of 20 runs pass the whole test, even with both requirement changes. F2 alone blocks 13–14 runs. Fixing F3 by policy would still leave real at most about 6/20 (F2 blocks 14).
- Before step 16, every variant had 0 passes (step 12, table F).

Review of a summary table built from step 16 (pasted by the user). The numbers match `results/followup.md` and `tables.md`, with these corrections:
- "F3 at 20 N is the only change that helps much on the real robot": not quite. The 0.25 s rule alone takes real F3 from 1–7 to 8–11 passes. 20 N then adds about 6 more for est. RMS (9 → 15).
- "Yield idea ... rejected": it was reported as a requirement option, not rejected. Under PERS it passes 4 of the 5 wrist-pull runs, not all of them.
- The F2 sim fix also has a pass condition: at least 4 of the last 5 fresh samples must be true. Without fresh evidence at the end, the run is Unknown, not a pass.
