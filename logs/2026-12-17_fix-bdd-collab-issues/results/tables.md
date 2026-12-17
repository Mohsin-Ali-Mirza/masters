Runs: 40 sim, 20 real quadrant runs (+5 wrist_pull, reported separately).

### A. As recorded, paper reduction (Kleene AND): reproduces the data behind Table IV

| Fluent | Policy | Sim P/F/U/M | n | Real P/F/U/M | n |
|---|---|---|---|---|---|
| F1 | P1.1 E1.1 (GT, distance) | 40/0/0/0 | 4 | 0/0/0/20 | - |
| F1 | P1.1 E1.2 (GT, centre) | 40/0/0/0 | 4 | 0/0/0/20 | - |
| F1 | P1.1 E1.3 (GT, footprint) | 40/0/0/0 | 4 | 0/0/0/20 | - |
| F1 | P1.2 E1.1 (ArUco, distance) | 0/0/40/0 | 4 | 19/1/0/0 | 4 |
| F1 | P1.2 E1.2 (ArUco, centre) | 0/0/40/0 | 4 | 20/0/0/0 | 4 |
| F1 | P1.2 E1.3 (ArUco, footprint) | 0/0/40/0 | 4 | 20/0/0/0 | 4 |
| F2 | P2.1 E2.1 | 0/40/0/0 | 57 | 0/0/20/0 | 496 |
| F3 | P3.1 E3.1 (measured, inst.) | 22/18/0/0 | 1652 | 1/19/0/0 | 2506 |
| F3 | P3.1 E3.2 (measured, RMS) | 40/0/0/0 | 1627 | 3/17/0/0 | 2481 |
| F3 | P3.2 E3.1 (estimated, inst.) | 40/0/0/0 | 1654 | 1/19/0/0 | 2506 |
| F3 | P3.2 E3.2 (estimated, RMS) | 40/0/0/0 | 1628 | 7/13/0/0 | 2481 |
| F4 | P1.1 E1.1 (GT, distance) | 31/9/0/0 | 4 | 0/0/0/20 | - |
| F4 | P1.1 E1.2 (GT, centre) | 40/0/0/0 | 4 | 0/0/0/20 | - |
| F4 | P1.1 E1.3 (GT, footprint) | 32/8/0/0 | 4 | 0/0/0/20 | - |
| F4 | P1.2 E1.1 (ArUco, distance) | 33/4/3/0 | 4 | 14/5/1/0 | 4 |
| F4 | P1.2 E1.2 (ArUco, centre) | 37/0/3/0 | 4 | 18/1/1/0 | 4 |
| F4 | P1.2 E1.3 (ArUco, footprint) | 32/5/3/0 | 4 | 14/6/0/0 | 4 |

### B. Fixed observations, paper reduction (Kleene AND)

| Fluent | Policy | Sim P/F/U/M | n | Real P/F/U/M | n |
|---|---|---|---|---|---|
| F1 | P1.1 E1.1 (GT, distance) | 40/0/0/0 | 4 | 0/0/0/20 | - |
| F1 | P1.1 E1.2 (GT, centre) | 40/0/0/0 | 4 | 0/0/0/20 | - |
| F1 | P1.1 E1.3 (GT, footprint) | 40/0/0/0 | 4 | 0/0/0/20 | - |
| F1 | P1.2 E1.1 (ArUco centre, distance) | 0/0/40/0 | 22 | 20/0/0/0 | 20 |
| F1 | P1.2 E1.2 (ArUco centre, centre) | 0/0/40/0 | 22 | 20/0/0/0 | 20 |
| F1 | P1.2 E1.3 (ArUco centre, footprint) | 0/0/40/0 | 22 | 20/0/0/0 | 20 |
| F2 | P2.1 E2.1 (fixed: real gripper, source stamps, mismatch=U) | 0/40/0/0 | 332 | 0/19/1/0 | 506 |
| F2 | same + causal outlier gate (experiment) | 0/39/1/0 | 332 | 0/19/1/0 | 506 |
| F2 | reference: GT container + gripper (sim only) | 40/0/0/0 | 33 | 0/0/0/20 | - |
| F3 | P3.1 E3.1 (measured, inst.) | 22/18/0/0 | 1652 | 1/19/0/0 | 2506 |
| F3 | P3.1 E3.2 (measured, RMS) | 40/0/0/0 | 1627 | 3/17/0/0 | 2481 |
| F3 | P3.2 E3.1 (estimated, inst.) | 40/0/0/0 | 1654 | 1/19/0/0 | 2506 |
| F3 | P3.2 E3.2 (estimated, RMS) | 40/0/0/0 | 1628 | 7/13/0/0 | 2481 |
| F4 | P1.1 E1.1 (GT, distance) | 31/9/0/0 | 4 | 0/0/0/20 | - |
| F4 | P1.1 E1.2 (GT, centre) | 40/0/0/0 | 4 | 0/0/0/20 | - |
| F4 | P1.1 E1.3 (GT, footprint) | 32/8/0/0 | 4 | 0/0/0/20 | - |
| F4 | P1.2 E1.1 (ArUco centre, distance) | 30/8/2/0 | 19 | 8/11/1/0 | 28 |
| F4 | P1.2 E1.2 (ArUco centre, centre) | 37/0/3/0 | 19 | 16/2/2/0 | 28 |
| F4 | P1.2 E1.3 (ArUco centre, footprint) | 30/8/2/0 | 19 | 11/8/1/0 | 28 |

### C. Fixed observations, persistent reduction (violation/unknown must last >= 0.25 s)

| Fluent | Policy | Sim P/F/U/M | n | Real P/F/U/M | n |
|---|---|---|---|---|---|
| F1 | P1.1 E1.1 (GT, distance) | 40/0/0/0 | 4 | 0/0/0/20 | - |
| F1 | P1.1 E1.2 (GT, centre) | 40/0/0/0 | 4 | 0/0/0/20 | - |
| F1 | P1.1 E1.3 (GT, footprint) | 40/0/0/0 | 4 | 0/0/0/20 | - |
| F1 | P1.2 E1.1 (ArUco centre, distance) | 0/0/40/0 | 22 | 20/0/0/0 | 20 |
| F1 | P1.2 E1.2 (ArUco centre, centre) | 0/0/40/0 | 22 | 20/0/0/0 | 20 |
| F1 | P1.2 E1.3 (ArUco centre, footprint) | 0/0/40/0 | 22 | 20/0/0/0 | 20 |
| F2 | P2.1 E2.1 (fixed: real gripper, source stamps, mismatch=U) | 0/10/30/0 | 332 | 0/19/1/0 | 506 |
| F2 | same + causal outlier gate (experiment) | 0/6/34/0 | 332 | 0/19/1/0 | 506 |
| F2 | reference: GT container + gripper (sim only) | 40/0/0/0 | 33 | 0/0/0/20 | - |
| F3 | P3.1 E3.1 (measured, inst.) | 40/0/0/0 | 1652 | 8/12/0/0 | 2506 |
| F3 | P3.1 E3.2 (measured, RMS) | 40/0/0/0 | 1627 | 8/12/0/0 | 2481 |
| F3 | P3.2 E3.1 (estimated, inst.) | 40/0/0/0 | 1654 | 11/9/0/0 | 2506 |
| F3 | P3.2 E3.2 (estimated, RMS) | 40/0/0/0 | 1628 | 9/11/0/0 | 2481 |
| F4 | P1.1 E1.1 (GT, distance) | 31/9/0/0 | 4 | 0/0/0/20 | - |
| F4 | P1.1 E1.2 (GT, centre) | 40/0/0/0 | 4 | 0/0/0/20 | - |
| F4 | P1.1 E1.3 (GT, footprint) | 32/8/0/0 | 4 | 0/0/0/20 | - |
| F4 | P1.2 E1.1 (ArUco centre, distance) | 31/8/1/0 | 19 | 9/10/1/0 | 28 |
| F4 | P1.2 E1.2 (ArUco centre, centre) | 39/0/1/0 | 19 | 17/2/1/0 | 28 |
| F4 | P1.2 E1.3 (ArUco centre, footprint) | 31/8/1/0 | 19 | 12/8/0/0 | 28 |

### D. F3 sensitivity to the force limit (recorded norms re-thresholded)

| Policy | Limit | Sim AND | Sim PERS | Real AND | Real PERS |
|---|---|---|---|---|---|
| P3.1 E3.1 | 15 N | 22/18/0/0 | 40/0/0/0 | 1/19/0/0 | 8/12/0/0 |
| P3.1 E3.1 | 20 N | 36/4/0/0 | 40/0/0/0 | 10/10/0/0 | 16/4/0/0 |
| P3.1 E3.1 | 25 N | 40/0/0/0 | 40/0/0/0 | 16/4/0/0 | 20/0/0/0 |
| P3.1 E3.1 | 30 N | 40/0/0/0 | 40/0/0/0 | 20/0/0/0 | 20/0/0/0 |
| P3.1 E3.2 | 15 N | 40/0/0/0 | 40/0/0/0 | 3/17/0/0 | 8/12/0/0 |
| P3.1 E3.2 | 20 N | 40/0/0/0 | 40/0/0/0 | 12/8/0/0 | 15/5/0/0 |
| P3.1 E3.2 | 25 N | 40/0/0/0 | 40/0/0/0 | 19/1/0/0 | 20/0/0/0 |
| P3.1 E3.2 | 30 N | 40/0/0/0 | 40/0/0/0 | 20/0/0/0 | 20/0/0/0 |
| P3.2 E3.1 | 15 N | 40/0/0/0 | 40/0/0/0 | 1/19/0/0 | 11/9/0/0 |
| P3.2 E3.1 | 20 N | 40/0/0/0 | 40/0/0/0 | 8/12/0/0 | 15/5/0/0 |
| P3.2 E3.1 | 25 N | 40/0/0/0 | 40/0/0/0 | 15/5/0/0 | 17/3/0/0 |
| P3.2 E3.1 | 30 N | 40/0/0/0 | 40/0/0/0 | 17/3/0/0 | 17/3/0/0 |
| P3.2 E3.2 | 15 N | 40/0/0/0 | 40/0/0/0 | 7/13/0/0 | 9/11/0/0 |
| P3.2 E3.2 | 20 N | 40/0/0/0 | 40/0/0/0 | 13/7/0/0 | 15/5/0/0 |
| P3.2 E3.2 | 25 N | 40/0/0/0 | 40/0/0/0 | 16/4/0/0 | 17/3/0/0 |
| P3.2 E3.2 | 30 N | 40/0/0/0 | 40/0/0/0 | 17/3/0/0 | 17/3/0/0 |

### E. Force norm during transport (recorded, per setting; P3.2 = estimated)

| Provider | Setting | median of per-run p50 | median of per-run p95 | median of per-run max |
|---|---|---|---|---|
| P3.1 measured | sim | 1.8 N | 6.0 N | 14.8 N |
| P3.1 measured | real | 3.4 N | 12.8 N | 20.8 N |
| P3.2 estimated | sim | 0.1 N | 6.0 N | 11.9 N |
| P3.2 estimated | real | 4.0 N | 11.3 N | 21.3 N |

### F. Scenario oracle Oracle(s) = G AND B AND T per run (B = behaviour reported success in all runs)

Primary policy per fluent (one choice per fluent; this selection is ours, not the paper's): F1 ArUco centre-containment, F2 P2.1/E2.1, F3 estimated RMS (P3.2/E3.2), F4 ArUco centre-containment.

| Variant | Sim P/F/U | Real P/F/U |
|---|---|---|
| as recorded, all 17 clauses, AND | 0/40/0 | 0/20/0 |
| as recorded, primary clauses, AND | 0/40/0 | 0/14/6 |
| fixed, primary clauses, AND | 0/40/0 | 0/20/0 |
| fixed, primary clauses, PERS 0.25 s | 0/10/30 | 0/20/0 |

ArUco container-centre (fixed frame) vs GT after the place, sim: median of per-run medians 4.4 mm, max 8.2 mm over 40 runs.
