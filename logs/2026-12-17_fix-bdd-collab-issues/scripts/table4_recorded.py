"""Recompute Table IV (P/F/U/M per policy, median n) from the recorded
/bdd/status trinaries, using the paper's reduction: conjunction in B3 over all
evaluations within the fluent interval; M if no evaluation.
Quadrant runs only (wrist_pull excluded), as in the paper.
Usage: python3 -P table4_recorded.py <status_dir> [--include-wrist]"""
import collections, glob, json, statistics, sys
d = sys.argv[1]
incl_wrist = "--include-wrist" in sys.argv
POL = ["pick-distance-gt","pick-center-gt","pick-footprint-gt","pick-distance-aruco","pick-center-aruco","pick-footprint-aruco",
       "container-not-dropped","force-instantaneous","force-rms","estimated-force-instantaneous","estimated-force-rms",
       "place-distance-gt","place-center-gt","place-footprint-gt","place-distance-aruco","place-center-aruco","place-footprint-aruco"]
def reduce(vals):
    if not vals: return "M"
    if 0 in vals: return "F"
    if 2 in vals: return "U"
    return "P"
tab = collections.defaultdict(lambda: collections.defaultdict(collections.Counter))
ns = collections.defaultdict(lambda: collections.defaultdict(list))
for f in sorted(glob.glob(f"{d}/*.json")):
    r = json.load(open(f))
    if "wrist_pull" in r["scenario"] and not incl_wrist: continue
    for p in POL:
        tr = r["fluents"][p + "-policy"]["trinaries"]
        vals = [v for _, v, _ in tr]
        tab[p][r["setting"]][reduce(vals)] += 1
        ns[p][r["setting"]].append(len(vals))
print(f"{'policy':32s} {'sim P/F/U/M':>14s} {'n':>6s}   {'real P/F/U/M':>14s} {'n':>6s}")
for p in POL:
    row = []
    for s in ("sim", "real"):
        c = tab[p][s]; n = ns[p][s]
        row.append(f"{c['P']}/{c['F']}/{c['U']}/{c['M']}".rjust(14) + " " + (f"{statistics.median(n):.0f}" if n and statistics.median(n) else "-").rjust(6))
    print(f"{p:32s} {row[0]}   {row[1]}")
