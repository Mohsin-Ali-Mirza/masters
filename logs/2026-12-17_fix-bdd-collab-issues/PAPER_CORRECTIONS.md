# Corrections for "One Test, Two Worlds" (nguyen2026_bdd_collab.pdf)

There is no LaTeX source in the workspace, so nothing in the paper itself was edited. This
file lists every statement that the data or code contradicts, with replacement text. All
numbers come from this log folder (`results/table4_recorded.txt`, `results/tables.md`,
`LOG.md`). Replacement text is a proposal; the authors decide the final wording.

---

## 1. Table IV does not match the recorded dataset (2 rows)

| Row | Paper | Recorded in the dataset | Why |
|---|---|---|---|
| F2 P2.1/E2.1, Reality | 0/19/1/0, n=226 | **0/0/20/0, n=496** | The real execution model never published the gripper frame `g_pinch` to TF (it published `/ee_pose`), so every online F2 evaluation was Unknown. Re-evaluated offline with `/ee_pose`, the result is 0/19/1/0 (n=506). The paper's row was presumably produced that way, but the paper does not say so. |
| F4 P1.1/E1.1, Simulation | 36/4/0/0 | **31/9/0/0** | Not reproducible from the shipped 40 sim runs. |
| F4 P1.1/E1.3, Simulation | 35/5/0/0 | **32/8/0/0** | Not reproducible from the shipped 40 sim runs. |

All other 14 rows match the data exactly.

**Update (LOG.md step 16):** the paper's two F4 ground-truth rows are reproduced exactly (36/4/0/0 and
35/5/0/0) when the GT pose is evaluated at the **handle** (GT centre × (0, −0.12, 0.04)) instead of the
container centre. The paper's GT rows were most likely computed on the handle frame, the same frame
the ArUco rows used through the `drawer_handle` mapping (§3). The paper should say which frame was
judged. Per the scene model, the container centre is what F4 specifies.

**Required:** either replace these rows with the recorded values, or state which runs or
which offline evaluation produced them.

## 2. RQ1 claim: the observation specification was not portable for F2

The paper (Sec. V-C) says: "the same acceptance criteria and observation policies apply in both
settings (RQ1) ... marker-, transform-, and wrench-based policies operate in both settings."
For F2 the transform-based policy did **not** operate on the physical robot: `g_pinch` was
published to `/tf` by `collab_icra_sim_*.robmot` but to `/ee_pose` by `collab_icra_real.robmot`.

**Proposed text:** "On the physical robot, the gripper pose required by F2 was initially bound to
a different ROS interface (`/ee_pose`) than in simulation (TF), so F2 could not be evaluated
online; we evaluated it offline from the recorded `/ee_pose`. The execution model has since been
corrected to publish the gripper frame to TF in both settings." (Fixed in
`collab_icra_real.robmot` on branch `fix/paper-issues`.)

Table V should also count this binding difference. It is one of the "simulation-specific
observation bindings" (−48/+2), and it **was** a functional difference, not just configuration.

## 3. The ArUco "container" observation measured the handle, not the container

`collab_sim_perception.yml` and `table_setup.yml` mapped the scenario object `collab-scn:drawer`
to the TF frame `drawer_handle`. The scene model puts the handle 0.12 m from the container
centre (`drawer-root`). Static sim data shows ArUco-minus-GT = (0.00, −0.12…−0.14, +0.04) m in the
container frame.

Consequences for the text:
- Every P1.2 row (F1/F4 ArUco) judged the **handle** position, and P1.1 (GT) the **centre**. Part
  of the P1.1-vs-P1.2 difference that Sec. V-C(a) attributes to observation sensitivity (RQ2) is
  this frame mismatch.
- With the frame fixed (offsets validated against GT: 1.95 cm, the same as the handle mapping),
  the ArUco container centre agrees with GT to **4.4 mm** (sim, after the place). Live, it reads
  0.394 m vs GT 0.394 m.
- Corrected F4 ArUco (P1.2), Kleene AND:

  | Evaluator | Sim (paper → corrected) | Real (paper → corrected) |
  |---|---|---|
  | E1.1 | 33/4/3 → 30/8/2 | 14/5/1 → **8/11/1** |
  | E1.2 | 37/0/3 → 37/0/3 | 18/1/1 → 16/2/2 |
  | E1.3 | 32/5/3 → 30/8/2 | 14/6/0 → **11/8/1** |

  Measured at the true container centre, more real placements fail.
- Corrected F1 ArUco real: 20/0/0 on all three evaluators (E1.1 was 19/1/0).

## 4. F2 explanation (Sec. V-C(c)) is incomplete

The paper says: "Most F2 runs nevertheless fail in both settings ... Jumps in the available
ArUco-derived container pose temporarily increase the estimated container-gripper distance."

What the data shows (`LOG.md` steps 5, 6, 13, 14):
1. **Stale poses with fresh stamps (the dominant cause, especially right after the pick).** The
   perception stamped marker poses with the processing time, and the object node (2 Hz) re-stamped
   a pose up to 0.5 s old with `now`. The handle-gripper distance in the first 2 s after the pick
   had a median of 0.10–0.14 m, against 0.03 m over the whole transport. A live run with capture-time
   stamps measured the real age of the container pose at a **0.36 s** median, while the old stamps
   claimed **0.04 s**.
2. **ArUco pose errors (the remainder).** The handle-side marker is partly hidden by the fingers
   (7.6 cm median error vs GT), and the back marker flips in about 5% of samples (p95 error 33 cm).
3. **Real robot:** the execution model grasps 0.05 m off the detected handle (`grasp-offset`), so
   the absolute 0.12 m threshold leaves about 6 cm for all estimation error.
4. Ground truth (sim) shows the container was **never** dropped: the handle-gripper distance is a
   constant 0.024 m and F2 passes 40/40.

**Proposed text:** "F2 failed in all runs although the container was never dropped (simulator
ground truth: 40/40 pass). The failures stem from the container observation: marker-derived poses
were time-stamped at processing time, which made poses up to ~0.5 s old appear current, and the
remaining marker pose errors (occlusion by the fingers, planar pose ambiguity) exceed the 0.12 m
threshold. F2 as specified is therefore not decidable with this observation provider."

## 5. RQ3: temporally incompatible evidence was dropped, not reported as unknown

Introduction: "If the required observations are missing or temporally incompatible, the fluent
remains undetermined." Sec. IV-C: "observations that do not satisfy this temporal constraint are
ignored." The code (`LinearDistanceEvaluator.report_mismatched_time = False`) did the latter.
So the intro's claim was not what ran, and the dropped evidence never showed in the results
(sim F2 median n=57 out of ~330 possible 20 Hz evaluations).

**Fix applied in the code:** mismatched inputs now give Unknown (bdd-dsl, `fix/paper-issues`).
Make the intro and Sec. IV-C agree with each other and with the code.

## 6. Run-level reduction should be stated, with its sensitivity

The reduction (Sec. V-B) lets one False sample out of ~2,500 fail a run. With a reduction that
requires a violation to last ≥ 0.25 s (now selectable in bdd_exec_ros2), the F3 results change
substantially:

| F3 policy | Real, AND (paper) | Real, persistent 0.25 s |
|---|---|---|
| P3.1 E3.1 | 1/19/0 | 8/12/0 |
| P3.1 E3.2 | 3/17/0 | 8/12/0 |
| P3.2 E3.1 | 1/19/0 | 11/9/0 |
| P3.2 E3.2 | 7/13/0 | 9/11/0 |

Sim P3.1/E3.1 goes from 22/18 to 40/0. Report the reduction as a design parameter.

## 7. F3 limit conflicts with the interaction trigger

Compliance mode is entered at > 10 N lateral force for 0.1 s, and the compliance limit is 15 N
(`1.5 × 10 N` in `configured_evaluators/icra.py`). In the real runs the force p95 is 11–13 N and the
per-run maximum is about 21 N. Human guidance itself crosses the limit, so most real F3 failures
reflect the threshold choice rather than non-compliance. Real pass rates by limit (AND):

| Limit | 15 N | 20 N | 25 N | 30 N |
|---|---|---|---|---|
| P3.2 E3.2 | 7/13 | 13/7 | 16/4 | 17/3 |

The discussion already concedes "a fixed force threshold may be insufficient". The results
section should say that the 15 N limit is within the range of the intended interaction forces.
Not changed in the code: choosing the limit is a requirements decision.

## 8. F4 ground-truth failures come from the specification, not the placement

- The place motion drives the **gripper/handle** to the sampled spot, but F4 judges the
  **container centre**, which sits 0.12 m away in a direction set by the tray yaw.
- E1.1 (< 0.30 m from the workspace centre) rejects targets the test itself samples: near-left
  targets can lie up to 0.46 m from the centre.
- The GT failures are concentrated in near_left (8/10 fail E1.1). Say so, or align the target
  frame and threshold with the criterion.

## 9. Scenario oracle never reported

Eq. (5) defines Oracle(s), but no oracle verdicts are reported. From the data: **every run fails
or is unknown** in every variant. With all 17 clauses as recorded, 0/40 sim and 0/20 real runs
pass. The abstract and conclusion should not imply that the acceptance test passes in either
setting.

## 10. Run selection not disclosed

The earlier export `bdd_collab_real-broken_fr` shows the following:
- far_right `run-20260907T155613…` was replaced, because its bag has 0 `/bdd/status` messages
  (the BDD evaluator side failed).
- The replacement far_right run and 4 of 5 wrist-pull runs were recorded on 2026-09-08, a day later.

Add one sentence on exclusions and re-recordings.

## 11. Minor

- Sec. II-C ends without a full stop ("...executed together, and compared").
- Sec. IV-C: "transfrom" → "transform".
- Sec. VI: "tray-drop" → "container-drop" (the paper says "container" everywhere else).
- Fig. 4/6 captions and Table IV: state which reduction and which offline steps were used.
