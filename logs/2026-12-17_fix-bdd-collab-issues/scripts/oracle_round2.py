"""Step 17: scenario oracle Oracle(s) = Kleene AND over the fluents, per run, for the round-2
(step 16) variants. Reads results/followup_per_run.json and results/reeval/*.json (F3).
B (behaviour reported success) is true in every run, so it does not change the result.
Usage: python3 -P oracle_round2.py <log_dir>"""
import collections, glob, json, sys
from bdd_dsl.models.observation import TrinaryStamped, make_trin_policy_persistent, trin_policy_and
from trinary import Unknown
L = sys.argv[1]
pr = json.load(open(f"{L}/results/followup_per_run.json"))
rv = {json.load(open(f))["run"]: f for f in glob.glob(f"{L}/results/reeval/*.json")}
VAL = {1: True, 0: False, 2: Unknown}; PERS = make_trin_policy_persistent(0.25)
def f3(run, key, lim, red):
    tl = json.load(open(rv[run]))["policies"][key]
    tl = [[x[0], (1 if x[2] <= lim else 0) if x[2] is not None else x[1]] for x in tl]
    if not tl: return "M"
    v, _ = red([TrinaryStamped(x[0], VAL[x[1]]) for x in tl]); return "P" if v is True else ("F" if v is False else "U")
def kand(vs):
    if "F" in vs: return "F"
    if "U" in vs or "M" in vs: return "U"
    return "P"
HOLD = "hold last pose <= 2 s if gripper stayed > 0.20 m away"; BASE4 = "ArUco, baseline (fixed frame)"
F2 = "marker_2 only (drop the finger-occluded handle marker)"; F2T = "REQUIREMENT CHANGE: lag 0.24 s + marker_2 + 2 s later, threshold 0.17 m"
EVS = ("distance", "center", "footprint")
VARIANTS = {
  "A primary clauses (F1 cam centre, F2, F3 est. RMS 15 N, F4 cam centre)":
     lambda r, d: [d[f"F1|{HOLD}|center"], d[f"F2-ABS|{F2}"], f3(r, "estimated-force-rms-recorded", 15, PERS), d[f"F4|{BASE4}|center"]],
  "B all camera + force clauses as specified (3 F1, F2, 4 F3 at 15 N, 3 F4)":
     lambda r, d: [d[f"F1|{HOLD}|{e}"] for e in EVS] + [d[f"F2-ABS|{F2}"]] +
                  [f3(r, k, 15, PERS) for k in ("force-instantaneous-recorded", "force-rms-recorded", "estimated-force-instantaneous-recorded", "estimated-force-rms-recorded")] +
                  [d[f"F4|{BASE4}|{e}"] for e in EVS],
  "C primary clauses with the requirement changes (F2 0.17 m, F3 est. RMS 20 N)†":
     lambda r, d: [d[f"F1|{HOLD}|center"], d[f"F2-ABS|{F2T}"], f3(r, "estimated-force-rms-recorded", 20, PERS), d[f"F4|{BASE4}|center"]],
}
print("| Oracle variant | Sim P/F/U | Real P/F/U | which fluent blocks (real F/U runs) |"); print("|---|---|---|---|")
for name, fn in VARIANTS.items():
    c = {"sim": collections.Counter(), "real": collections.Counter()}; block = collections.Counter()
    for run, d in pr.items():
        if "wrist_pull" in run: continue
        st = "real" if "bdd_collab_real" in run else "sim"
        vs = fn(run, d); o = kand(vs); c[st][o] += 1
        if st == "real" and o != "P":
            names = ["F1", "F2", "F3", "F4"] if len(vs) == 4 else ["F1"] * 3 + ["F2"] + ["F3"] * 4 + ["F4"] * 3
            for n in sorted({n for n, v in zip(names, vs) if v != "P"}): block[n] += 1
    f = lambda x: f"{x['P']}/{x['F']}/{x['U']}"
    print(f"| {name} | {f(c['sim'])} | {f(c['real'])} | " + ", ".join(f"{k} {v}" for k, v in sorted(block.items())) + " |")
