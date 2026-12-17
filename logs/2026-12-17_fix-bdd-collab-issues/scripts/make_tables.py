"""Build the corrected result tables from results/reeval/*.json.

Reductions (run-level verdict of one policy), both from the patched bdd-dsl:
  AND        trin_policy_and (the paper's)
  PERS       make_trin_policy_persistent(0.25)  (violation must last >= 0.25 s)
Run verdict letters: P (True), F (False), U (Unknown), M (no evaluation).
Quadrant runs only (wrist_pull excluded) unless stated, as in the paper.
Usage: python3 -P make_tables.py <reeval_dir>  > tables.md
"""
import collections, glob, json, statistics, sys
from bdd_dsl.models.observation import TrinaryStamped, make_trin_policy_persistent, trin_policy_and
from trinary import Unknown

D = sys.argv[1]
runs = [json.load(open(f)) for f in sorted(glob.glob(f"{D}/*.json"))]
quad = [r for r in runs if "wrist_pull" not in r["scenario"]]
VAL = {1: True, 0: False, 2: Unknown}
PERS = make_trin_policy_persistent(0.25)


def verdict(tl, red):
    if not tl: return "M"
    v, _ = red([TrinaryStamped(x[0], VAL[x[1]]) for x in tl])
    return "P" if v is True else ("F" if v is False else "U")


def row(rs, key, red, limit=None):
    c = collections.Counter(); ns = []
    for r in rs:
        tl = r["policies"].get(key, [])
        if limit is not None:  # re-threshold force policies from the recorded norms
            tl = [[t, (1 if x[2] <= limit else 0) if x[2] is not None else (2 if v == 2 else v), x[2]]
                  for x in tl for t, v in [(x[0], x[1])]]
        c[verdict(tl, red)] += 1; ns.append(len(tl))
    med = statistics.median(ns) if ns else 0
    return f"{c['P']}/{c['F']}/{c['U']}/{c['M']}", (f"{med:.0f}" if med else "-")


def table(title, rows, rs_by_setting, red):
    print(f"\n### {title}\n")
    print("| Fluent | Policy | Sim P/F/U/M | n | Real P/F/U/M | n |")
    print("|---|---|---|---|---|---|")
    for fl, label, key in rows:
        s = row(rs_by_setting["sim"], key, red); re_ = row(rs_by_setting["real"], key, red)
        print(f"| {fl} | {label} | {s[0]} | {s[1]} | {re_[0]} | {re_[1]} |")


by = {"sim": [r for r in quad if r["setting"] == "sim"], "real": [r for r in quad if r["setting"] == "real"]}
print(f"Runs: {len(by['sim'])} sim, {len(by['real'])} real quadrant runs "
      f"(+{len([r for r in runs if 'wrist_pull' in r['scenario']])} wrist_pull, reported separately).")

REC = [("F1", "P1.1 E1.1 (GT, distance)", "pick-distance-gt-recorded"), ("F1", "P1.1 E1.2 (GT, centre)", "pick-center-gt-recorded"),
       ("F1", "P1.1 E1.3 (GT, footprint)", "pick-footprint-gt-recorded"), ("F1", "P1.2 E1.1 (ArUco, distance)", "pick-distance-aruco-recorded"),
       ("F1", "P1.2 E1.2 (ArUco, centre)", "pick-center-aruco-recorded"), ("F1", "P1.2 E1.3 (ArUco, footprint)", "pick-footprint-aruco-recorded"),
       ("F2", "P2.1 E2.1", "container-not-dropped-recorded"),
       ("F3", "P3.1 E3.1 (measured, inst.)", "force-instantaneous-recorded"), ("F3", "P3.1 E3.2 (measured, RMS)", "force-rms-recorded"),
       ("F3", "P3.2 E3.1 (estimated, inst.)", "estimated-force-instantaneous-recorded"), ("F3", "P3.2 E3.2 (estimated, RMS)", "estimated-force-rms-recorded"),
       ("F4", "P1.1 E1.1 (GT, distance)", "place-distance-gt-recorded"), ("F4", "P1.1 E1.2 (GT, centre)", "place-center-gt-recorded"),
       ("F4", "P1.1 E1.3 (GT, footprint)", "place-footprint-gt-recorded"), ("F4", "P1.2 E1.1 (ArUco, distance)", "place-distance-aruco-recorded"),
       ("F4", "P1.2 E1.2 (ArUco, centre)", "place-center-aruco-recorded"), ("F4", "P1.2 E1.3 (ArUco, footprint)", "place-footprint-aruco-recorded")]
FIX = [("F1", "P1.1 E1.1 (GT, distance)", "pick-gt-distance"), ("F1", "P1.1 E1.2 (GT, centre)", "pick-gt-center"),
       ("F1", "P1.1 E1.3 (GT, footprint)", "pick-gt-footprint"), ("F1", "P1.2 E1.1 (ArUco centre, distance)", "pick-aruco-fixed-distance"),
       ("F1", "P1.2 E1.2 (ArUco centre, centre)", "pick-aruco-fixed-center"), ("F1", "P1.2 E1.3 (ArUco centre, footprint)", "pick-aruco-fixed-footprint"),
       ("F2", "P2.1 E2.1 (fixed: real gripper, source stamps, mismatch=U)", "container-not-dropped-fixed"),
       ("F2", "same + causal outlier gate (experiment)", "container-not-dropped-fixed-gated"),
       ("F2", "reference: GT container + gripper (sim only)", "container-not-dropped-gt"),
       ("F3", "P3.1 E3.1 (measured, inst.)", "force-instantaneous-recorded"), ("F3", "P3.1 E3.2 (measured, RMS)", "force-rms-recorded"),
       ("F3", "P3.2 E3.1 (estimated, inst.)", "estimated-force-instantaneous-recorded"), ("F3", "P3.2 E3.2 (estimated, RMS)", "estimated-force-rms-recorded"),
       ("F4", "P1.1 E1.1 (GT, distance)", "place-gt-distance"), ("F4", "P1.1 E1.2 (GT, centre)", "place-gt-center"),
       ("F4", "P1.1 E1.3 (GT, footprint)", "place-gt-footprint"), ("F4", "P1.2 E1.1 (ArUco centre, distance)", "place-aruco-fixed-distance"),
       ("F4", "P1.2 E1.2 (ArUco centre, centre)", "place-aruco-fixed-center"), ("F4", "P1.2 E1.3 (ArUco centre, footprint)", "place-aruco-fixed-footprint")]

table("A. As recorded, paper reduction (Kleene AND): reproduces the data behind Table IV", REC, by, trin_policy_and)
table("B. Fixed observations, paper reduction (Kleene AND)", FIX, by, trin_policy_and)
table("C. Fixed observations, persistent reduction (violation/unknown must last >= 0.25 s)", FIX, by, PERS)

# ---- F3 limit sensitivity ----
print("\n### D. F3 sensitivity to the force limit (recorded norms re-thresholded)\n")
print("| Policy | Limit | Sim AND | Sim PERS | Real AND | Real PERS |")
print("|---|---|---|---|---|---|")
for label, key in (("P3.1 E3.1", "force-instantaneous-recorded"), ("P3.1 E3.2", "force-rms-recorded"),
                   ("P3.2 E3.1", "estimated-force-instantaneous-recorded"), ("P3.2 E3.2", "estimated-force-rms-recorded")):
    for lim in (15.0, 20.0, 25.0, 30.0):
        cells = [row(by[s], key, red, lim)[0] for s in ("sim",) for red in (trin_policy_and, PERS)] + \
                [row(by[s], key, red, lim)[0] for s in ("real",) for red in (trin_policy_and, PERS)]
        print(f"| {label} | {lim:.0f} N | " + " | ".join(cells) + " |")

# ---- force distribution during interaction (why 15 N conflicts with the 10 N trigger) ----
print("\n### E. Force norm during transport (recorded, per setting; P3.2 = estimated)\n")
print("| Provider | Setting | median of per-run p50 | median of per-run p95 | median of per-run max |")
print("|---|---|---|---|---|")
for label, key in (("P3.1 measured", "force-instantaneous-recorded"), ("P3.2 estimated", "estimated-force-instantaneous-recorded")):
    for s in ("sim", "real"):
        p50, p95, mx = [], [], []
        for r in by[s]:
            xs = sorted(x[2] for x in r["policies"][key] if x[2] is not None)
            if xs:
                p50.append(xs[len(xs) // 2]); p95.append(xs[int(0.95 * (len(xs) - 1))]); mx.append(xs[-1])
        print(f"| {label} | {s} | {statistics.median(p50):.1f} N | {statistics.median(p95):.1f} N | {statistics.median(mx):.1f} N |")

# ---- Oracle(s) ----
def oracle(r, keys, red):
    vals = [verdict(r["policies"].get(k, []), red) for k in keys]
    if "F" in vals: return "F"
    if "U" in vals or "M" in vals: return "U"
    return "P"

print("\n### F. Scenario oracle Oracle(s) = G AND B AND T per run (B = behaviour reported success in all runs)\n")
print("Primary policy per fluent (one choice per fluent; this selection is ours, not the paper's): "
      "F1 ArUco centre-containment, F2 P2.1/E2.1, F3 estimated RMS (P3.2/E3.2), F4 ArUco centre-containment.\n")
print("| Variant | Sim P/F/U | Real P/F/U |")
print("|---|---|---|")
variants = [
    ("as recorded, all 17 clauses, AND", [k for _, _, k in REC], trin_policy_and),
    ("as recorded, primary clauses, AND", ["pick-center-aruco-recorded", "container-not-dropped-recorded", "estimated-force-rms-recorded", "place-center-aruco-recorded"], trin_policy_and),
    ("fixed, primary clauses, AND", ["pick-aruco-fixed-center", "container-not-dropped-fixed", "estimated-force-rms-recorded", "place-aruco-fixed-center"], trin_policy_and),
    ("fixed, primary clauses, PERS 0.25 s", ["pick-aruco-fixed-center", "container-not-dropped-fixed", "estimated-force-rms-recorded", "place-aruco-fixed-center"], PERS),
]
for name, keys, red in variants:
    cells = []
    for s in ("sim", "real"):
        c = collections.Counter(oracle(r, keys, red) for r in by[s]); cells.append(f"{c['P']}/{c['F']}/{c['U']}")
    print(f"| {name} | {cells[0]} | {cells[1]} |")

# ---- ArUco centre accuracy ----
errs = [r["diag"]["place_aruco_centre_vs_gt_err_median"] for r in by["sim"] if "place_aruco_centre_vs_gt_err_median" in r["diag"]]
print(f"\nArUco container-centre (fixed frame) vs GT after the place, sim: median of per-run medians "
      f"{statistics.median(errs)*1000:.1f} mm, max {max(errs)*1000:.1f} mm over {len(errs)} runs.")
