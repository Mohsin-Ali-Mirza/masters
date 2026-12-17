"""Offline re-evaluation of every recorded run with the fixes applied.

What is re-derived from the raw bag data (nothing in the dataset is modified):

  container pose (ArUco)  : composed from the recorded marker TFs (marker_1 / marker_2,
                            base_link) with the marker->drawer_root offsets now in
                            markers.yml / table_setup.yml; each sample keeps the marker
                            TF's own stamp (no 2 Hz hold, no re-stamping with `now`).
  container handle (ArUco): same, with the existing marker->drawer_handle offsets.
  gripper                 : sim TF `g_pinch`; real `/ee_pose` (= g_pinch wrt base_link,
                            what the real execution model published instead of TF).
  ground truth (sim)      : /sim/ground_truth/recognized_objects (container centre);
                            GT handle = GT root * handle-in-root (0, -0.12, 0.04).
  workspaces              : recorded /recognized_objects (static model poses).

Evaluators: E1.1 distance < 0.30 m, E1.2/E1.3 via the installed PlanarContainmentEvaluator
objects from bdd_exec_ros2.configured_evaluators.icra (same parameters as the paper);
E2.1 distance < 0.12 m with the max time offset 0.1 s and the NEW bdd-dsl semantics
(mismatch -> Unknown, identical re-deliveries ignored), driven by a 20 Hz tick like the
TF provider. F3 is recomputed from the force norms recorded in the /bdd/status reasons.

Known deviations from what a fixed live system would produce (see LOG.md):
  * marker TF stamps in the bags are processing-time stamps (the capture-time fix cannot be
    applied retroactively; images were not recorded), so a processing latency remains;
  * markers were detected at the recorded camera/processing rate, not at a 20 Hz object rate.

Output: one JSON per run in <out>/ with per-policy timelines [[stamp, value], ...]
(value 1 = True, 0 = False, 2 = Unknown) and a few diagnostics.
Usage: python3 -P reeval.py <status_dir> <out_dir> <run_dir>...
"""
import bisect, json, math, os, re, sys
import numpy as np
from scipy.spatial.transform import Rotation as R
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from geometry_msgs.msg import Pose
from rdflib import URIRef
from bdd_dsl.models.observation import ObservationStamped
from bdd_exec_ros2.observation import DetectedEntityPose
from bdd_exec_ros2.configured_evaluators import icra

status_dir, out_dir, runs = sys.argv[1], sys.argv[2], sys.argv[3:]
os.makedirs(out_dir, exist_ok=True)
T = lambda s: s.sec + s.nanosec * 1e-9
SCN = "https://secorolab.github.io/models/demos/collab/scene/"
DRAWER, WALL, ROBOT = URIRef(SCN + "drawer"), URIRef(SCN + "wall-ws"), URIRef(SCN + "robot-ws")
MAX_OFFSET, F2_THR, TICK = 0.1, 0.12, 0.05


def M(x, y, z, roll, pitch, yaw):
    m = np.eye(4); m[:3, :3] = R.from_euler("xyz", [roll, pitch, yaw]).as_matrix(); m[:3, 3] = [x, y, z]; return m


OFFS = {
    "sim": {"root": {"marker_1": M(-0.065, -0.04, -0.10, -1.5708, 0, 0), "marker_2": M(0, -0.04, -0.10, 1.5708, 0, -3.14159)},
            "handle": {"marker_1": M(-0.065, 0, 0.02, -1.5708, 0, 0), "marker_2": M(0, 0, -0.22, 1.5708, 0, -3.14159)}},
    "real": {"root": {"marker_1": M(0.0575, -0.04, -0.10, -1.5708, 0, 0), "marker_2": M(0, -0.04, -0.10, 1.5708, 0, -3.14159)},
             "handle": {"marker_1": M(0.0575, 0, 0.02, -1.5708, 0, 0), "marker_2": M(0, 0, -0.22, 1.5708, 0, -3.14159)}},
}
H_IN_ROOT = np.eye(4); H_IN_ROOT[:3, 3] = [0, -0.12, 0.04]


def mat(p, q):
    m = np.eye(4); m[:3, :3] = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix(); m[:3, 3] = [p.x, p.y, p.z]; return m


def to_pose(m, yaw_only=True):
    p = Pose(); p.position.x, p.position.y, p.position.z = (float(v) for v in m[:3, 3])
    rot = R.from_matrix(m[:3, :3])
    if yaw_only:  # same as the `upright` option: an object on a table has no roll/pitch
        fwd = m[:3, 0]; rot = R.from_euler("z", math.atan2(fwd[1], fwd[0]))
    q = rot.as_quat(); p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = (float(v) for v in q)
    return p


def containment(evaluator, obj_pose, ws_uri, ws_pose, stamp):
    obs = [ObservationStamped(URIRef("urn:o"), URIRef("urn:p"), stamp, DetectedEntityPose(DRAWER, obj_pose)),
           ObservationStamped(URIRef("urn:w"), URIRef("urn:p"), stamp, DetectedEntityPose(ws_uri, ws_pose))]
    v, _ = evaluator.evaluate(obs)
    return 1 if v is True else (0 if v is False else 2)


MAX_TF_AGE = 0.5  # object_pose_node: a marker older than this is not reported


def emulate_object_node(root, lo, hi):
    """Emulate the FIXED object_pose_node at 20 Hz over [lo, hi]: each tick reports the
    newest marker-derived pose if it is at most MAX_TF_AGE old (stamped with the marker
    stamp; a pose already evaluated is not evaluated again), else reports no container
    (-> the containment/distance evaluators return Unknown). Poses whose marker stamp lies
    outside the fluent window are rejected by the policy's time constraint, as live.
    Returns [(stamp, 4x4 | None)]."""
    ts = [t for t, _ in root]; out = []; used = set(); t = lo
    while t <= hi + 1e-9:
        i = bisect.bisect_right(ts, t) - 1
        if i >= 0 and t - ts[i] <= MAX_TF_AGE:
            if i not in used and lo <= ts[i] <= hi:
                used.add(i); out.append((ts[i], root[i][1]))
        else:
            out.append((t, None))
        t += TICK
    return out


def location_policies(prefix, samples, ws_uri, ws_pose, centre_ev, foot_ev):
    """samples: [(stamp, 4x4 | None)] container-centre poses inside the fluent window;
    None = no container pose available at that stamp (Unknown)."""
    out = {f"{prefix}-distance": [], f"{prefix}-center": [], f"{prefix}-footprint": []}
    wp = np.array([ws_pose.position.x, ws_pose.position.y, ws_pose.position.z])
    for t, m in samples:
        if m is None:
            for k in out: out[k].append([t, 2])
            continue
        d = float(np.linalg.norm(m[:3, 3] - wp))
        out[f"{prefix}-distance"].append([t, 1 if d < 0.30 else 0, round(d, 4)])
        pose = to_pose(m)
        out[f"{prefix}-center"].append([t, containment(centre_ev, pose, ws_uri, ws_pose, t)])
        out[f"{prefix}-footprint"].append([t, containment(foot_ev, pose, ws_uri, ws_pose, t)])
    return out


GATE_DIST, GATE_SPEED, GATE_RESET, GATE_HIST = 0.06, 0.5, 3, 5


def gate(samples):
    """EXPERIMENT (not added to the perception code; see LOG.md step 13): causal outlier
    gate for marker-derived container poses. A sample is rejected if its
    position is farther than GATE_DIST + GATE_SPEED * dt from the median of the last
    GATE_HIST accepted positions (dt = time since the last accepted sample). After
    GATE_RESET consecutive rejections the gate re-initialises on the new sample, so a
    genuine fast move cannot lock it out. Uses only past container poses; the gripper is
    never consulted (that would make the test circular). samples: sorted [(t, xyz|4x4)]."""
    out, hist, last_t, rejected = [], [], None, 0
    for t, x in samples:
        pos = x[:3, 3] if getattr(x, "shape", None) == (4, 4) else x
        if hist:
            med = np.median(np.array(hist), axis=0)
            if np.linalg.norm(pos - med) > GATE_DIST + GATE_SPEED * (t - last_t) and rejected < GATE_RESET:
                rejected += 1
                continue
            if rejected >= GATE_RESET:
                hist = []
        rejected = 0
        hist = (hist + [pos])[-GATE_HIST:]; last_t = t
        out.append((t, x))
    return out


def f2_ticks(handle, grip, t0, t1, interp_grip=False):
    """Emulate the TF provider (20 Hz) + LinearDistanceEvaluator with the new semantics.
    handle/grip: sorted [(stamp, xyz)]. Returns [[stamp, value, dist|None]]."""
    hs = [t for t, _ in handle]; gs = [t for t, _ in grip]
    out, last = [], None
    t = t0
    while t <= t1 + 1e-9:
        ih = bisect.bisect_right(hs, t) - 1; ig = bisect.bisect_right(gs, t) - 1
        if ih < 0 or ig < 0:
            out.append([t, 2, None]); t += TICK; continue
        pair = (ih, ig)
        if pair != last:
            last = pair
            th, xh = handle[ih]; tg, xg = grip[ig]
            if abs(tg - th) <= MAX_OFFSET:
                d = float(np.linalg.norm(xh - xg))
                out.append([max(th, tg), 1 if d < F2_THR else 0, round(d, 4)])
            else:
                out.append([max(th, tg), 2, None])
        t += TICK
    return out


RIGID_TOL, RIGID_REF_S = 0.05, 1.0


def f2_rigid_ticks(handle, grip_m, t0, t1):
    """FAILED EXPERIMENT (see LOG.md step 13; not used in the tables or the code).
    E2.2 'container stays rigidly attached': the handle position expressed in the
    gripper frame must stay within RIGID_TOL of its reference, the median of the first
    RIGID_REF_S seconds of paired samples after E_PICK_END. Independent of the static
    grasp offset (the real execution model grasps 0.05 m off the detected handle).
    Same 20 Hz tick / 0.1 s pairing / mismatch=Unknown semantics as f2_ticks."""
    hs = [t for t, _ in handle]; gs = [t for t, _ in grip_m]
    rel, out, last, t = [], [], None, t0
    while t <= t1 + 1e-9:
        ih = bisect.bisect_right(hs, t) - 1; ig = bisect.bisect_right(gs, t) - 1
        if ih < 0 or ig < 0:
            out.append([t, 2, None]); t += TICK; continue
        if (ih, ig) != last:
            last = (ih, ig); th, xh = handle[ih]; tg, mg = grip_m[ig]
            if abs(tg - th) <= MAX_OFFSET:
                local = np.linalg.inv(mg) @ np.append(xh, 1.0)
                rel.append((max(th, tg), local[:3]))
                out.append([max(th, tg), None, None])
            else:
                out.append([max(th, tg), 2, None])
        t += TICK
    ref_pts = [x for tt, x in rel if tt <= t0 + RIGID_REF_S]
    if not ref_pts:
        ref_pts = [x for _, x in rel[:5]]
    if not ref_pts:
        return [[x[0], 2, None] for x in out]
    ref = np.median(np.array(ref_pts), axis=0)
    it = iter(rel)
    final = []
    for x in out:
        if x[1] is None:
            tt, loc = next(it); dev = float(np.linalg.norm(loc - ref))
            final.append([tt, 1 if dev <= RIGID_TOL else 0, round(dev, 4)])
        else:
            final.append(x)
    return final


def interp(ts, xs, t):
    i = bisect.bisect_left(ts, t)
    if i == 0 or i == len(ts): return None
    a, b = ts[i - 1], ts[i]; w = (t - a) / (b - a) if b > a else 0.0
    return xs[i - 1] + w * (xs[i] - xs[i - 1])


for run in runs:
    setting = "real" if "bdd_collab_real" in run else "sim"
    scen = run.split("/")[-4].replace("collab_icra_", "")
    name = f"{setting}__{scen}__{run.split('/')[-1]}"
    status = json.load(open(f"{status_dir}/{name}.json"))
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=f"{run}/bag", storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    ev = {}; markers = {"marker_1": [], "marker_2": []}; grip = []; grip_m = []; gt = []; ws = {}
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == "/bdd/events":
            m = deserialize_message(data, get_message(types[topic])); ev.setdefault(m.uri.rsplit("/", 1)[-1], T(m.stamp))
        elif topic == "/tf":
            for tr in deserialize_message(data, get_message(types[topic])).transforms:
                if tr.header.frame_id != "base_link": continue
                if tr.child_frame_id in markers:
                    markers[tr.child_frame_id].append((T(tr.header.stamp), mat(tr.transform.translation, tr.transform.rotation)))
                elif tr.child_frame_id == "g_pinch":
                    p = tr.transform.translation; grip.append((T(tr.header.stamp), np.array([p.x, p.y, p.z])))
                    grip_m.append((T(tr.header.stamp), mat(tr.transform.translation, tr.transform.rotation)))
        elif topic == "/ee_pose":
            m = deserialize_message(data, get_message(types[topic])); p = m.pose.position
            grip.append((T(m.header.stamp), np.array([p.x, p.y, p.z])))
            grip_m.append((T(m.header.stamp), mat(m.pose.position, m.pose.orientation)))
        elif topic == "/sim/ground_truth/recognized_objects":
            m = deserialize_message(data, get_message(types[topic]))
            for d in m.detections:
                if d.id == str(DRAWER): gt.append((T(m.header.stamp), mat(d.bbox.center.position, d.bbox.center.orientation)))
        elif topic == "/recognized_objects":
            m = deserialize_message(data, get_message(types[topic]))
            for d in m.detections:
                if d.id in (str(WALL), str(ROBOT)) and d.id not in ws:
                    ws[d.id] = d.bbox.center
    grip.sort(key=lambda x: x[0]); grip_m.sort(key=lambda x: x[0]); gt.sort(key=lambda x: x[0])
    rec = {"run": run, "setting": setting, "scenario": scen, "events": ev, "policies": {}, "diag": {}}
    pick_start, pick_end, place_start, place_end = (ev.get(k) for k in ("E_PICK_START", "E_PICK_END", "E_PLACE_START", "E_PLACE_END"))
    off = OFFS[setting]
    root = sorted([(t, m @ off["root"][k]) for k, v in markers.items() for t, m in v], key=lambda x: x[0])
    handle = sorted([(t, (m @ off["handle"][k])[:3, 3]) for k, v in markers.items() for t, m in v], key=lambda x: x[0])
    rec["diag"]["marker_samples"] = {k: len(v) for k, v in markers.items()}
    P = rec["policies"]
    # ---------------- F1 / F4 -----------------
    if pick_start is not None:
        P.update(location_policies("pick-aruco-fixed-gated", emulate_object_node(gate(root), pick_start - 2.0, pick_start), WALL, ws[str(WALL)], icra.wall_ws_center_inside, icra.wall_ws_footprint_inside))
        win = emulate_object_node(root, pick_start - 2.0, pick_start)
        P.update(location_policies("pick-aruco-fixed", win, WALL, ws[str(WALL)], icra.wall_ws_center_inside, icra.wall_ws_footprint_inside))
        if gt:
            g = [(t, m) for t, m in gt if pick_start - 2.0 <= t <= pick_start]
            P.update(location_policies("pick-gt", g, WALL, ws[str(WALL)], icra.wall_ws_center_inside, icra.wall_ws_footprint_inside))
    if place_end is not None:
        P.update(location_policies("place-aruco-fixed-gated", emulate_object_node(gate(root), place_end, place_end + 2.0), ROBOT, ws[str(ROBOT)], icra.robot_ws_center_inside, icra.robot_ws_footprint_inside))
        win = emulate_object_node(root, place_end, place_end + 2.0)
        P.update(location_policies("place-aruco-fixed", win, ROBOT, ws[str(ROBOT)], icra.robot_ws_center_inside, icra.robot_ws_footprint_inside))
        if gt:
            g = [(t, m) for t, m in gt if place_end <= t <= place_end + 2.0]
            P.update(location_policies("place-gt", g, ROBOT, ws[str(ROBOT)], icra.robot_ws_center_inside, icra.robot_ws_footprint_inside))
            # ArUco accuracy against GT for the container centre (static after the place)
            errs = []
            gts = [t for t, _ in gt]
            for t, m in win:
                if m is None: continue
                i = min(range(len(gt)), key=lambda k: abs(gts[k] - t))
                errs.append(float(np.linalg.norm(m[:3, 3] - gt[i][1][:3, 3])))
            if errs: rec["diag"]["place_aruco_centre_vs_gt_err_median"] = float(np.median(errs))
    # ---------------- F2 -----------------
    if pick_end is not None and place_start is not None and grip:
        P["container-not-dropped-fixed"] = f2_ticks(handle, grip, pick_end, place_start)
        P["container-not-dropped-fixed-gated"] = f2_ticks(gate(handle), grip, pick_end, place_start)
        P["container-attached-rigid-gated"] = f2_rigid_ticks(gate(handle), grip_m, pick_end, place_start)
        if gt:
            gts = [t for t, _ in gt]; gxs = [x for x in gt]
            gh = [(t, (m @ H_IN_ROOT)[:3, 3]) for t, m in gt if pick_end <= t <= place_start]
            gtimes = [t for t, _ in grip]; gpos = [x for _, x in grip]
            ref = []
            for t, x in gh:
                g = interp(gtimes, gpos, t)
                if g is not None:
                    d = float(np.linalg.norm(x - g)); ref.append([t, 1 if d < F2_THR else 0, round(d, 4)])
            P["container-not-dropped-gt"] = ref
    # ---------------- F3 (from recorded reasons) -----------------
    for pol in ("force-instantaneous", "force-rms", "estimated-force-instantaneous", "estimated-force-rms"):
        tr = status["fluents"][pol + "-policy"]["trinaries"]
        vals = []
        for t, v, why in tr:
            mm = re.search(r"force norm ([0-9.]+) N", why)
            vals.append([t, v, float(mm.group(1)) if mm else None])
        P[pol + "-recorded"] = vals
    # recorded originals, for side-by-side
    for pol, fl in status["fluents"].items():
        P[pol.replace("-policy", "") + "-recorded"] = P.get(pol.replace("-policy", "") + "-recorded") or [[t, v] for t, v, _ in fl["trinaries"]]
    with open(f"{out_dir}/{name}.json", "w") as fh:
        json.dump(rec, fh)
    print(name, {k: len(v) for k, v in P.items() if "fixed" in k or "-gt" in k}, flush=True)
