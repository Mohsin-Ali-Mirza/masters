"""Step 16: follow-up fixes (the "Table IV as cases" plan plus extra ideas), each with a
control that a real failure is still caught. Reads results/cache/*.pkl (cache_runs.py)
and results/reeval/*.json (recorded F3 force norms). Nothing in the dataset is modified.

Every variant is evaluated with the same machinery as reeval.py (20 Hz tick, 0.1 s pairing,
mismatch -> Unknown, installed icra evaluators) and reduced with BOTH run-level reductions:
AND (the paper's) and PERS (make_trin_policy_persistent(0.25)).

Controls (synthetic failures injected into the recorded data; see LOG.md step 16):
  F1/F4 "moved container": every marker pose is shifted 0.6 m in +y of base_link before the
        evaluation, i.e. the container is somewhere else. A fix must give FALSE.
  F2 "drop": from t_d = middle of the transport on, every marker pose is multiplied by
        G(t_d) G(t)^-1 (G = gripper pose), i.e. the container stays where it was at t_d while
        the gripper moves on. The recorded observation noise and visibility are preserved.
        A fix must give FALSE.
  F3 wrist-pull runs: the person deliberately pulls; the estimated-wrench policy must stay
        FALSE in these runs (and the measured one for gripper pulls).
Usage: python3 -P followup_experiments.py <log_dir>   (prints markdown; JSON to results/)
"""
import bisect, collections, glob, json, math, pickle, sys
import numpy as np
from scipy.spatial.transform import Rotation as R
from geometry_msgs.msg import Pose
from rdflib import URIRef
from bdd_dsl.models.observation import ObservationStamped, TrinaryStamped, make_trin_policy_persistent, trin_policy_and
from bdd_exec_ros2.observation import DetectedEntityPose
from bdd_exec_ros2.configured_evaluators import icra
from trinary import Unknown

LOG = sys.argv[1]
SCN = "https://secorolab.github.io/models/demos/collab/scene/"
DRAWER, WALL, ROBOT = URIRef(SCN + "drawer"), URIRef(SCN + "wall-ws"), URIRef(SCN + "robot-ws")
MAX_OFFSET, TICK, MAX_TF_AGE = 0.1, 0.05, 0.5
VAL = {1: True, 0: False, 2: Unknown}
PERS = make_trin_policy_persistent(0.25)


def M(x, y, z, roll, pitch, yaw):
    m = np.eye(4); m[:3, :3] = R.from_euler("xyz", [roll, pitch, yaw]).as_matrix(); m[:3, 3] = [x, y, z]; return m


OFFS = {  # identical to reeval.py / markers.yml / table_setup.yml
    "sim": {"root": {"marker_1": M(-0.065, -0.04, -0.10, -1.5708, 0, 0), "marker_2": M(0, -0.04, -0.10, 1.5708, 0, -3.14159)},
            "handle": {"marker_1": M(-0.065, 0, 0.02, -1.5708, 0, 0), "marker_2": M(0, 0, -0.22, 1.5708, 0, -3.14159)}},
    "real": {"root": {"marker_1": M(0.0575, -0.04, -0.10, -1.5708, 0, 0), "marker_2": M(0, -0.04, -0.10, 1.5708, 0, -3.14159)},
             "handle": {"marker_1": M(0.0575, 0, 0.02, -1.5708, 0, 0), "marker_2": M(0, 0, -0.22, 1.5708, 0, -3.14159)}},
}
H_IN_ROOT = np.eye(4); H_IN_ROOT[:3, 3] = [0, -0.12, 0.04]


def verdict(tl, red):
    if not tl: return "M"
    v, _ = red([TrinaryStamped(x[0], VAL[x[1]]) for x in tl])
    return "P" if v is True else ("F" if v is False else "U")


def absorb(tl, persist=1.0, tail=5, need=4):
    """F2-specific run-level reduction ('a drop is absorbing'). A dropped container cannot
    return into the gripper by itself before the place, so isolated FALSE samples between
    TRUE ones are measurement errors, and a visibility gap between two TRUE stretches
    cannot hide a drop. FALSE if fresh FALSE samples span >= persist seconds with no TRUE
    between them (Unknown samples are skipped); else TRUE if at least `need` of the last
    `tail` fresh samples are TRUE; else UNKNOWN. Returns 'P'/'F'/'U'/'M'."""
    if not tl: return "M"
    fresh = [(x[0], x[1]) for x in tl if x[1] in (0, 1)]
    start = None
    for t, v in fresh:
        if v == 0:
            start = t if start is None else start
            if t - start >= persist: return "F"
        else:
            start = None
    last = [v for _, v in fresh[-tail:]]
    return "P" if len(last) == tail and sum(last) >= need else "U"


def count(vs):
    c = collections.Counter(vs); return f"{c['P']}/{c['F']}/{c['U']}" + (f"/{c['M']}M" if c["M"] else "")


def upright(m):
    """Keep only the yaw of a container pose (an object standing on a table or carried
    level has no roll/pitch). The position is rebuilt around the marker position, so a
    flipped marker normal cannot throw the container 0.1-0.2 m off through the offset."""
    out = m.copy(); fwd = m[:3, 0]
    out[:3, :3] = R.from_euler("z", math.atan2(fwd[1], fwd[0])).as_matrix()
    return out


def compose(markers, off, which=("marker_1", "marker_2"), up=False, tilt=None):
    """Container frame (root or handle) from marker poses. With up=True, the container
    orientation is reduced to yaw before the offset is applied:
    C = M * O; C_pos = M_pos + C_rot * (O_rot^T O_pos)  ->  C_rot := yaw(C_rot)."""
    out = []
    for k in which:
        for t, m in markers[k]:
            if tilt is not None and math.degrees(math.asin(min(1.0, abs(m[2, 2])))) > tilt:
                continue  # wall-mounted marker: its normal must be ~horizontal on a level container
            c = m @ off[k]
            if up:
                p_in_c = off[k][:3, :3].T @ off[k][:3, 3]
                cu = upright(c); cu[:3, 3] = m[:3, 3] + cu[:3, :3] @ p_in_c; c = cu
            out.append((t, c))
    return sorted(out, key=lambda x: x[0])


def to_pose(xyz, quat):
    p = Pose(); p.position.x, p.position.y, p.position.z = (float(v) for v in xyz)
    p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = (float(v) for v in quat); return p


def mpose(m):
    fwd = m[:3, 0]; q = R.from_euler("z", math.atan2(fwd[1], fwd[0])).as_quat()
    return to_pose(m[:3, 3], q)


def containment(ev, m, ws_uri, ws_pose, t):
    obs = [ObservationStamped(URIRef("urn:o"), URIRef("urn:p"), t, DetectedEntityPose(DRAWER, mpose(m))),
           ObservationStamped(URIRef("urn:w"), URIRef("urn:p"), t, DetectedEntityPose(ws_uri, ws_pose))]
    v, _ = ev.evaluate(obs); return 1 if v is True else (0 if v is False else 2)


def object_node(root, lo, hi, hold=0.0, grip=None, contact=0.20):
    """20 Hz emulation of the fixed object node over [lo, hi] (as reeval.py), plus an
    optional HOLD: when no fresh marker pose exists, the last pose seen at most `hold`
    seconds ago is re-used, but only while the gripper has stayed farther than `contact`
    from the container since that observation (nothing can have moved a static container
    that nobody touched). hold=0 is the unmodified behaviour."""
    ts = [t for t, _ in root]; out = []; used = set(); t = lo
    gts = [x for x, _ in grip] if grip else []
    while t <= hi + 1e-9:
        i = bisect.bisect_right(ts, t) - 1
        if i >= 0 and t - ts[i] <= MAX_TF_AGE:
            if i not in used and lo <= ts[i] <= hi:
                used.add(i); out.append((ts[i], root[i][1]))
        elif i >= 0 and hold > 0 and t - ts[i] <= hold and grip:
            a, b = bisect.bisect_left(gts, ts[i]), bisect.bisect_right(gts, t)
            seg = [g for _, g in grip[a:b]]
            near = min((np.linalg.norm(g[:3, 3] - root[i][1][:3, 3]) for g in seg), default=1e9)
            out.append((t, root[i][1] if near > contact else None))
        else:
            out.append((t, None))
        t += TICK
    return out


def location(samples, ws_uri, ws_pose, centre_ev, foot_ev):
    wp = np.array([ws_pose.position.x, ws_pose.position.y, ws_pose.position.z])
    out = {"distance": [], "center": [], "footprint": []}
    for t, m in samples:
        if m is None:
            for k in out: out[k].append([t, 2])
            continue
        out["distance"].append([t, 1 if np.linalg.norm(m[:3, 3] - wp) < 0.30 else 0])
        out["center"].append([t, containment(centre_ev, m, ws_uri, ws_pose, t)])
        out["footprint"].append([t, containment(foot_ev, m, ws_uri, ws_pose, t)])
    return out


def f2_ticks(handle, grip, t0, t1, thr=0.12, ring=None):
    hs = [t for t, _ in handle]; gs = [t for t, _ in grip]; out, last, t = [], None, t0
    while t <= t1 + 1e-9:
        ih = bisect.bisect_right(hs, t) - 1; ig = bisect.bisect_right(gs, t) - 1
        if ih < 0 or ig < 0:
            out.append([t, 2, None]); t += TICK; continue
        if (ih, ig) != last:
            last = (ih, ig); th, xh = handle[ih]; tg, mg = grip[ig]
            if abs(tg - th) <= MAX_OFFSET and th >= t0 - MAX_OFFSET:
                d = float(np.linalg.norm(xh[:3, 3] - mg[:3, 3]))
                if ring is not None: d = abs(d - ring)  # rotation-free: |marker-gripper| must stay near the model distance
                out.append([max(th, tg), 1 if d < thr else 0, d])
            else:
                out.append([max(th, tg), 2, None])
        t += TICK
    return out


def median_filter(tl, win=0.5, thr=0.12):
    """Evaluation-level filter: the value at t is the median of the distances of the
    samples in (t - win, t]; Unknown samples stay Unknown."""
    out = []; ds = [(x[0], x[2]) for x in tl if x[2] is not None]; dts = [t for t, _ in ds]
    for x in tl:
        if x[2] is None: out.append(x); continue
        a = bisect.bisect_right(dts, x[0] - win); b = bisect.bisect_right(dts, x[0])
        med = float(np.median([d for _, d in ds[a:b]])); out.append([x[0], 1 if med < thr else 0, med])
    return out


def inject_drop(markers, grip, td):
    """Container stays where it was at td: marker(t) -> G(td) G(t)^-1 marker(t) for t >= td."""
    gts = [t for t, _ in grip]
    gat = lambda t: grip[max(0, min(len(grip) - 1, bisect.bisect_left(gts, t)))][1]
    Gd = gat(td); out = {}
    for k, v in markers.items():
        out[k] = [(t, (Gd @ np.linalg.inv(gat(t)) @ m) if t >= td else m) for t, m in v]
    return out


def late_drop_time(r, pe, pls, travel=0.30):
    """Latest time from which the gripper still ends >= `travel` away before the place:
    the hardest drop that is still physically visible to a 0.12 m distance check."""
    gts = [t for t, _ in r["grip"]]; gend = r["grip"][min(len(gts) - 1, bisect.bisect_left(gts, pls))][1][:3, 3]
    a, b = bisect.bisect_left(gts, pe), bisect.bisect_left(gts, pls)
    for i in range(b - 1, a, -1):
        if np.linalg.norm(r["grip"][i][1][:3, 3] - gend) >= travel: return gts[i]
    return pe + 0.5 * (pls - pe)


def shift(markers, dx):
    S = np.eye(4); S[0, 3] = dx
    return {k: [(t, S @ m) for t, m in v] for k, v in markers.items()}


runs = [pickle.load(open(f, "rb")) for f in sorted(glob.glob(f"{LOG}/results/cache/*.pkl"))]
reev = {json.load(open(f))["run"]: f for f in glob.glob(f"{LOG}/results/reeval/*.json")}
quad = [r for r in runs if "wrist_pull" not in r["scenario"]]
by = {"sim": [r for r in quad if r["setting"] == "sim"], "real": [r for r in quad if r["setting"] == "real"]}
per_run = collections.defaultdict(dict)
md = []
P = md.append


def ws(r, uri):
    return to_pose(*r["ws"][str(uri)])


# ------------------------------------------------------------------ F1
P("## F1 (container in the wall workspace before the pick), ArUco, fixed container frame\n")
P("Window [pick_start - 2 s, pick_start], as in the paper. P/F/U per reduction. 'moved' = control with the container shifted 1.0 m in -x, away from the wall workspace (must be F).\n")
P("| Variant | Evaluator | Sim AND | Sim PERS | Real AND | Real PERS | Sim moved AND | Real moved AND | Sim agrees with GT |")
P("|---|---|---|---|---|---|---|---|---|")
F1V = [("baseline (fixed frame, no hold)", 0.0, 2.0), ("hold last pose <= 2 s if gripper stayed > 0.20 m away", 2.0, 2.0),
       ("earlier window [ps-3.5, ps-1.5], no hold", 0.0, "early")]
for label, hold, win in F1V:
    res = {}
    for st in ("sim", "real"):
        for mode in ("normal", "moved"):
            for r in by[st]:
                ps = r["events"]["E_PICK_START"]
                lo, hi = (ps - 3.5, ps - 1.5) if win == "early" else (ps - 2.0, ps)
                mk = r["markers"] if mode == "normal" else shift(r["markers"], -1.0)
                root = compose(mk, OFFS[st]["root"])
                tl = location(object_node(root, lo, hi, hold=hold, grip=r["grip"]), WALL, ws(r, WALL), icra.wall_ws_center_inside, icra.wall_ws_footprint_inside)
                for ev_name, x in tl.items():
                    for red_name, red in (("AND", trin_policy_and), ("PERS", PERS)):
                        res.setdefault((st, mode, ev_name, red_name), []).append(verdict(x, red))
                        if mode == "normal" and red_name == "AND":
                            per_run[r["run"]][f"F1|{label}|{ev_name}"] = verdict(x, red)
    for ev_name in ("distance", "center", "footprint"):
        gt_ok = "-"
        if True:
            agree = 0
            for i, r in enumerate(by["sim"]):
                ps = r["events"]["E_PICK_START"]
                g = [(t, m) for t, m in r["gt"] if ps - 2.0 <= t <= ps]
                gv = verdict(location(g, WALL, ws(r, WALL), icra.wall_ws_center_inside, icra.wall_ws_footprint_inside)[ev_name], trin_policy_and)
                agree += res[("sim", "normal", ev_name, "AND")][i] == gv
            gt_ok = f"{agree}/40"
        P(f"| {label} | {ev_name} | {count(res[('sim','normal',ev_name,'AND')])} | {count(res[('sim','normal',ev_name,'PERS')])} | "
          f"{count(res[('real','normal',ev_name,'AND')])} | {count(res[('real','normal',ev_name,'PERS')])} | "
          f"{count(res[('sim','moved',ev_name,'AND')])} | {count(res[('real','moved',ev_name,'AND')])} | {gt_ok} |")

# ------------------------------------------------------------------ F2
P("\n## F2 (container not dropped during transport)\n")
P("P/F/U. 'drop' = control: container left behind at mid-transport (must be F). "
  "Drop caught = runs whose verdict is F. Sim GT reference: 40/0/0.\n")
P("ABS = absorbing reduction (F if FALSE persists >= 1 s with no TRUE in between; P if >= 4 of the last 5 fresh samples are TRUE; else U).\n")
P("| Variant | Sim AND | Sim PERS | Sim ABS | Real AND | Real PERS | Real ABS | Sim drop caught AND/PERS/ABS | Real drop caught AND/PERS/ABS | Slip run (real far_right 091527) AND/PERS/ABS |")
P("|---|---|---|---|---|---|---|---|---|---|")
F2V = [
    ("baseline (fixed stamps, both markers, 6D)", dict()),
    ("window starts 1 s after pick end", dict(delay=1.0)),
    ("window starts 2 s after pick end", dict(delay=2.0)),
    ("window starts 3 s after pick end", dict(delay=3.0)),
    ("marker_2 only (drop the finger-occluded handle marker)", dict(which=("marker_2",))),
    ("upright container (yaw only)", dict(up=True)),
    ("marker_2 only + upright", dict(which=("marker_2",), up=True)),
    ("0.5 s median of the distance", dict(med=0.5)),
    ("marker_2 only, reject marker normals tilted > 10 deg", dict(which=("marker_2",), tilt=10.0)),
    ("marker_2 only, tilt gate 10 deg, 0.5 s median", dict(which=("marker_2",), tilt=10.0, med=0.5)),
    ("marker_2 + upright + 0.5 s median", dict(which=("marker_2",), up=True, med=0.5)),
    ("marker_2 + upright + 0.5 s median + start 2 s later", dict(which=("marker_2",), up=True, med=0.5, delay=2.0)),
    ("real: pair markers with the gripper 0.24 s earlier (emulates capture stamps)", dict(lag={"real": 0.24})),
    ("real lag 0.24 s + marker_2 + 2 s later start", dict(lag={"real": 0.24}, which=("marker_2",), delay=2.0)),
    ("REQUIREMENT CHANGE: lag 0.24 s + marker_2 + 2 s later, threshold 0.17 m", dict(lag={"real": 0.24}, which=("marker_2",), delay=2.0, thr=0.17)),
    ("rotation-free: | |marker_2 - gripper| - 0.22 m | < 0.12 m", dict(ring=True)),
    ("rotation-free, 2 s later start", dict(ring=True, delay=2.0)),
    ("rotation-free, 2 s later start, real lag 0.24 s", dict(ring=True, delay=2.0, lag={"real": 0.24})),
    ("REQUIREMENT CHANGE: baseline, threshold 0.17 m (= 0.12 + real grasp offset 0.05)", dict(thr=0.17)),
    ("REQUIREMENT CHANGE: marker_2 + upright + median, threshold 0.17 m", dict(which=("marker_2",), up=True, med=0.5, thr=0.17)),
]
f2_dist = {}
for label, o in F2V:
    res = collections.defaultdict(list); slip = {}
    for st in ("sim", "real"):
        for r in by[st]:
            pe, pls = r["events"]["E_PICK_END"], r["events"]["E_PLACE_START"]
            t0 = pe + o.get("delay", 0.0); thr = o.get("thr", 0.12)
            for mode in ("normal", "drop", "droplate"):
                mk = r["markers"] if mode == "normal" else inject_drop(r["markers"], r["grip"], pe + 0.5 * (pls - pe) if mode == "drop" else late_drop_time(r, pe, pls))
                if o.get("lag", {}).get(st): mk = {k: [(t - o["lag"][st], m) for t, m in v] for k, v in mk.items()}
                if o.get("ring"):  # marker_2 ORIGIN only: no marker orientation is used at all
                    h = sorted([(t, m) for t, m in mk["marker_2"]], key=lambda x: x[0])
                else:
                    h = compose(mk, OFFS[st]["handle"], o.get("which", ("marker_1", "marker_2")), o.get("up", False), o.get("tilt"))
                tl = f2_ticks(h, r["grip"], t0, pls, thr, ring=0.22 if o.get("ring") else None)
                if o.get("med"): tl = median_filter(tl, o["med"], thr)
                for red_name, red in (("AND", trin_policy_and), ("PERS", PERS), ("ABS", None)):
                    v = absorb(tl) if red is None else verdict(tl, red); res[(st, mode, red_name)].append(v)
                    if mode == "normal" and red_name == "AND": per_run[r["run"]][f"F2|{label}"] = v
                    if "091527" in r["run"] and mode == "normal": slip[red_name] = v
                    if mode == "normal" and red_name == "ABS": per_run[r["run"]][f"F2-ABS|{label}"] = v
                if mode == "normal" and label in (F2V[0][0], F2V[6][0]):
                    ok = [x[2] for x in tl if x[2] is not None]
                    if ok: f2_dist.setdefault(label, {}).setdefault(st, []).append((float(np.median(ok)), float(np.percentile(ok, 95))))
    caught = lambda st, red: f"{res[(st,'drop',red)].count('F')}+{res[(st,'droplate',red)].count('F')}/{2*len(by[st])}"
    P(f"| {label} | {count(res[('sim','normal','AND')])} | {count(res[('sim','normal','PERS')])} | {count(res[('sim','normal','ABS')])} | "
      f"{count(res[('real','normal','AND')])} | {count(res[('real','normal','PERS')])} | {count(res[('real','normal','ABS')])} | "
      f"{caught('sim','AND')}/{caught('sim','PERS')}/{caught('sim','ABS')} | {caught('real','AND')}/{caught('real','PERS')}/{caught('real','ABS')} | "
      f"{slip.get('AND')}/{slip.get('PERS')}/{slip.get('ABS')} |")
P("\nMedian over runs of the per-run median / p95 handle-gripper distance (m):\n")
for label, d in f2_dist.items():
    P(f"- {label}: " + "; ".join(f"{st} median {np.median([a for a, _ in v]):.3f}, p95 {np.median([b for _, b in v]):.3f}" for st, v in d.items()))

# F2: accuracy of the variants against GT (sim): handle position error during transport
P("\nSim, handle position error against GT during transport (all samples of 40 runs):\n")
P("| Variant | median | p95 | share > 0.06 m |")
P("|---|---|---|---|")
for label, o in [("both markers, 6D", {}), ("marker_2, 6D", dict(which=("marker_2",))), ("both, upright", dict(up=True)), ("marker_2, upright", dict(which=("marker_2",), up=True))]:
    errs = []
    for r in by["sim"]:
        pe, pls = r["events"]["E_PICK_END"], r["events"]["E_PLACE_START"]
        gts = [t for t, _ in r["gt"]]
        for t, m in compose(r["markers"], OFFS["sim"]["handle"], o.get("which", ("marker_1", "marker_2")), o.get("up", False)):
            if not pe <= t <= pls: continue
            i = bisect.bisect_left(gts, t)
            cand = [j for j in (i - 1, i) if 0 <= j < len(gts)]
            j = min(cand, key=lambda j: abs(gts[j] - t))
            if abs(gts[j] - t) > 0.05: continue  # GT is published at 2 Hz: compare only near-coincident samples
            errs.append(float(np.linalg.norm(m[:3, 3] - (r["gt"][j][1] @ H_IN_ROOT)[:3, 3])))
    e = np.array(errs)
    P(f"| {label} | {np.median(e):.3f} | {np.percentile(e, 95):.3f} | {np.mean(e > 0.06):.1%} (n={len(e)}) |")

# ------------------------------------------------------------------ F3
P("\n## F3 (robot compliant during transport): wrist-pull controls\n")
P("The 5 wrist-pull runs, where the person deliberately pulls on the wrist (behind the FT sensor) and on the gripper. "
  "A change of evaluator, reduction or limit is only acceptable if these pulls are still caught (F). Quadrant rows for comparison.\n")
P("| Provider / evaluator | Limit | Reduction | Wrist-pull runs P/F/U | Real quadrant P/F/U | Sim P/F/U |")
P("|---|---|---|---|---|---|")
wp = [r for r in runs if "wrist_pull" in r["scenario"]]
F3K = [("measured, inst.", "force-instantaneous-recorded"), ("measured, RMS", "force-rms-recorded"),
       ("estimated, inst.", "estimated-force-instantaneous-recorded"), ("estimated, RMS", "estimated-force-rms-recorded")]
REEV = {}
def rev(r):
    if r["run"] not in REEV: REEV[r["run"]] = json.load(open(reev[r["run"]]))
    return REEV[r["run"]]
def relimit(tl, lim):
    return [[x[0], (1 if x[2] <= lim else 0) if x[2] is not None else x[1]] for x in tl]
for name, key in F3K:
    for lim in (15, 20, 25):
        for red_name, red in (("AND", trin_policy_and), ("PERS", PERS)):
            cells = []
            for group in (wp, by["real"], by["sim"]):
                cells.append(count([verdict(relimit(rev(r)["policies"][key], lim), red) for r in group]))
            P(f"| {name} | {lim} N | {red_name} | {cells[0]} | {cells[1]} | {cells[2]} |")

# F3 extra idea: "yielding" compliance. A force above the limit is a violation only if the
# end effector does not move (the robot resists instead of following the person).
P("\n### F3 extra idea: a force above the limit counts only if the robot does not yield\n")
P("Violation at t = (force norm > limit) AND (end-effector speed over the last 0.2 s < 0.02 m/s). "
  "Control 'stiff': the same force timeline with the end effector frozen (speed 0), i.e. a robot that does not comply. Must be F; denominators = runs that fail the plain limit under the same reduction.\n")
P("| Provider / evaluator | Limit | Real quadrant AND/PERS | Wrist-pull AND/PERS | Sim AND/PERS | Real 'stiff' control caught AND/PERS |")
P("|---|---|---|---|---|---|")
def speed_at(grip, gts, t, dt=0.2):
    a = bisect.bisect_left(gts, t - dt); b = bisect.bisect_right(gts, t) - 1
    if a >= len(grip) or b <= a: return None
    return float(np.linalg.norm(grip[b][1][:3, 3] - grip[a][1][:3, 3]) / max(gts[b] - gts[a], 1e-6))
def yield_tl(r, key, lim, stiff=False, vmin=0.02):
    gts = [t for t, _ in r["grip"]]; out = []
    for x in rev(r)["policies"][key]:
        if x[2] is None: out.append([x[0], x[1]]); continue
        if x[2] <= lim: out.append([x[0], 1]); continue
        v = 0.0 if stiff else speed_at(r["grip"], gts, x[0])
        out.append([x[0], 2 if v is None else (0 if v < vmin else 1)])
    return out
for name, key in (F3K[1], F3K[3]):
    for lim in (15,):
        row = []
        for group, stiff in ((by["real"], False), (wp, False), (by["sim"], False), (by["real"] + wp, True)):
            vs = {red_name: [verdict(yield_tl(r, key, lim, stiff), red) for r in group] for red_name, red in (("AND", trin_policy_and), ("PERS", PERS))}
            if stiff:
                n_any = sum(any(x[2] is not None and x[2] > lim for x in rev(r)["policies"][key]) for r in group)
                n_pers = sum(verdict(relimit(rev(r)["policies"][key], lim), PERS) == "F" for r in group)
                row.append(f"{vs['AND'].count('F')}/{n_any} / {vs['PERS'].count('F')}/{n_pers}")
            else:
                row.append(f"{count(vs['AND'])} / {count(vs['PERS'])}")
        P(f"| {name} | {lim} N | " + " | ".join(row) + " |")
# how fast does the arm move while the force is above 15 N?
P("\nEnd-effector speed while the estimated force is above 15 N (real quadrant runs, all such samples):")
sp = []
for r in by["real"]:
    gts = [t for t, _ in r["grip"]]
    for x in rev(r)["policies"]["estimated-force-instantaneous-recorded"]:
        if x[2] is not None and x[2] > 15:
            v = speed_at(r["grip"], gts, x[0]);
            if v is not None: sp.append(v)
sp = np.array(sp)
P(f"n={len(sp)}, median {np.median(sp):.3f} m/s, p10 {np.percentile(sp, 10):.3f} m/s, share < 0.02 m/s: {np.mean(sp < 0.02):.1%}\n")

# ------------------------------------------------------------------ F4
P("\n## F4 (container placed in the robot workspace)\n")
P("Window [place_end, place_end + 2 s]. P/F/U, AND. 'moved' = control (container shifted 1.0 m in +x, beyond the robot workspace; must be F).\n")
P("| Variant | Evaluator | Sim | Real | Sim moved | Real moved | Sim agrees with GT (same variant) |")
P("|---|---|---|---|---|---|---|")
F4V = [("ArUco, baseline (fixed frame)", {}), ("ArUco, marker_2 + upright", dict(which=("marker_2",), up=True)),
       ("ArUco, 0.5 s median of pose (static after place)", dict(med=True))]
def median_pose(samples, win=0.5):
    out = []; ok = [(t, m) for t, m in samples if m is not None]; ts = [t for t, _ in ok]
    for t, m in samples:
        if m is None: out.append((t, None)); continue
        a = bisect.bisect_right(ts, t - win); b = bisect.bisect_right(ts, t)
        mm = m.copy(); mm[:3, 3] = np.median(np.array([x[:3, 3] for _, x in ok[a:b]]), axis=0); out.append((t, mm))
    return out
for label, o in F4V:
    res = collections.defaultdict(list)
    for st in ("sim", "real"):
        for mode in ("normal", "moved"):
            for r in by[st]:
                pl = r["events"]["E_PLACE_END"]
                mk = r["markers"] if mode == "normal" else shift(r["markers"], 1.0)
                root = compose(mk, OFFS[st]["root"], o.get("which", ("marker_1", "marker_2")), o.get("up", False))
                s = object_node(root, pl, pl + 2.0)
                if o.get("med"): s = median_pose(s)
                for ev_name, x in location(s, ROBOT, ws(r, ROBOT), icra.robot_ws_center_inside, icra.robot_ws_footprint_inside).items():
                    res[(st, mode, ev_name)].append(verdict(x, trin_policy_and))
                    if mode == "normal": per_run[r["run"]][f"F4|{label}|{ev_name}"] = verdict(x, trin_policy_and)
    for ev_name in ("distance", "center", "footprint"):
        agree = 0
        for i, r in enumerate(by["sim"]):
            pl = r["events"]["E_PLACE_END"]
            g = [(t, m) for t, m in r["gt"] if pl <= t <= pl + 2.0]
            agree += res[("sim", "normal", ev_name)][i] == verdict(location(g, ROBOT, ws(r, ROBOT), icra.robot_ws_center_inside, icra.robot_ws_footprint_inside)[ev_name], trin_policy_and)
        P(f"| {label} | {ev_name} | {count(res[('sim','normal',ev_name)])} | {count(res[('real','normal',ev_name)])} | "
          f"{count(res[('sim','moved',ev_name)])} | {count(res[('real','moved',ev_name)])} | {agree}/40 |")

# F4 requirement-side options, judged with GT (sim): what would make GT agree with "the robot placed it fine"?
P("\nF4 with ground truth, requirement-side options (sim, AND). These change the requirement: report separately, needs approval.\n")
P("| Option | E1.1 distance | E1.3 footprint |")
P("|---|---|---|")
for label, frame, thr in (("as specified: centre, 0.30 m", "root", 0.30), ("judge the handle (= the frame the robot places), 0.30 m", "handle", 0.30),
                          ("centre, 0.46 m (= the farthest target the test samples)", "root", 0.46)):
    v1, v3 = [], []
    for r in by["sim"]:
        pl = r["events"]["E_PLACE_END"]; wsp = ws(r, ROBOT); wp_ = np.array([wsp.position.x, wsp.position.y, wsp.position.z])
        g = [(t, (m @ H_IN_ROOT) if frame == "handle" else m) for t, m in r["gt"] if pl <= t <= pl + 2.0]
        v1.append(verdict([[t, 1 if np.linalg.norm(m[:3, 3] - wp_) < thr else 0] for t, m in g], trin_policy_and))
        v3.append(verdict(location(g, ROBOT, wsp, icra.robot_ws_center_inside, icra.robot_ws_footprint_inside)["footprint"], trin_policy_and))
    P(f"| {label} | {count(v1)} | {count(v3) if frame == 'handle' else count(v3)} |")

# F4 real, per-run diagnosis without labels: is the failing verdict stable (the container
# really is there) or does the pose jump (measurement)?
P("\nF4 real, per-run diagnosis (ArUco centre, baseline). Spread = max distance of a container position from the median position in the 2 s after the place (the container is static then).\n")
P("| Run | E1.1 | E1.2 | E1.3 | dist. to ws centre (median) | spread | samples | diagnosis |")
P("|---|---|---|---|---|---|---|---|")
for r in by["real"]:
    pl = r["events"]["E_PLACE_END"]; wsp = ws(r, ROBOT); wp_ = np.array([wsp.position.x, wsp.position.y, wsp.position.z])
    s = [m for _, m in object_node(compose(r["markers"], OFFS["real"]["root"]), pl, pl + 2.0) if m is not None]
    k = lambda e: per_run[r["run"]][f"F4|{F4V[0][0]}|{e}"]
    if not s:
        P(f"| {r['scenario']} {r['run'][-22:-7]} | {k('distance')} | {k('center')} | {k('footprint')} | - | - | 0 | no evidence (Unknown) |"); continue
    xs = np.array([m[:3, 3] for m in s]); med = np.median(xs, axis=0); spread = float(np.max(np.linalg.norm(xs - med, axis=1)))
    d = float(np.linalg.norm(med - wp_))
    fails = [e for e in ("distance", "center", "footprint") if k(e) == "F"]
    if any(k(e) == "U" for e in ("distance", "center", "footprint")): diag = "partial evidence (Unknown samples)"
    elif not fails: diag = "pass"
    elif fails == ["distance"] and d < 0.46: diag = "SPEC: only E1.1 fails, at a distance inside the region the test samples targets from (<= 0.46 m)"
    elif spread > 0.05: diag = "TEST: pose jumps (> 5 cm) inside a static window"
    else:
        # would the median pose pass?  re-evaluate with the median pose only
        mm = s[0].copy(); mm[:3, 3] = med
        medv = location([(pl, mm)], ROBOT, wsp, icra.robot_ws_center_inside, icra.robot_ws_footprint_inside)
        diag = ("ROBOT: stable pose, really outside (" + ",".join(fails) + ")") if all(medv[e][0][1] == 0 for e in fails) \
            else "TEST: borderline, single samples cross the limit"
    P(f"| {r['scenario']} {r['run'][-22:-7]} | {k('distance')} | {k('center')} | {k('footprint')} | {d:.3f} | {spread:.3f} | {len(s)} | {diag} |")

print("\n".join(md))
json.dump(per_run, open(f"{LOG}/results/followup_per_run.json", "w"), indent=1)
