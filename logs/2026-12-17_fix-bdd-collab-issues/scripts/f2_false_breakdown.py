"""Which marker produces the remaining F2 false samples, and how far off is each
marker's handle estimate from the GT handle (sim)? Per-marker handle error vs GT
(GT root * handle-in-root, interpolated in time is NOT possible for orientation at
2 Hz while moving, so use nearest GT within 0.05 s only) and vs the gripper.
Usage: python3 -P f2_false_breakdown.py <run_dir>..."""
import bisect, json, sys
import numpy as np
from scipy.spatial.transform import Rotation as R
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
T = lambda s: s.sec + s.nanosec * 1e-9
def M(x, y, z, r, p, w):
    m = np.eye(4); m[:3, :3] = R.from_euler("xyz", [r, p, w]).as_matrix(); m[:3, 3] = [x, y, z]; return m
HANDLE = {"marker_1": M(-0.065, 0, 0.02, -1.5708, 0, 0), "marker_2": M(0, 0, -0.22, 1.5708, 0, -3.14159)}
H_IN_ROOT = np.eye(4); H_IN_ROOT[:3, 3] = [0, -0.12, 0.04]
def mat(p, q):
    m = np.eye(4); m[:3, :3] = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix(); m[:3, 3] = [p.x, p.y, p.z]; return m
agg = {k: {"n": 0, "far_from_grip": 0, "errs_gt": []} for k in HANDLE}
lat = []
for run in sys.argv[1:]:
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=f"{run}/bag", storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    ev = {}; mk = {k: [] for k in HANDLE}; grip = []; gt = []
    while r.has_next():
        topic, data, t_rec = r.read_next()
        if topic == "/bdd/events":
            m = deserialize_message(data, get_message(types[topic])); ev.setdefault(m.uri.rsplit("/",1)[-1], T(m.stamp))
        elif topic == "/tf":
            for tr in deserialize_message(data, get_message(types[topic])).transforms:
                if tr.header.frame_id != "base_link": continue
                if tr.child_frame_id in mk: mk[tr.child_frame_id].append((T(tr.header.stamp), mat(tr.transform.translation, tr.transform.rotation)))
                elif tr.child_frame_id == "g_pinch":
                    p = tr.transform.translation; grip.append((T(tr.header.stamp), np.array([p.x, p.y, p.z])))
        elif topic == "/sim/ground_truth/recognized_objects":
            m = deserialize_message(data, get_message(types[topic]))
            for d in m.detections:
                if d.id.endswith("/scene/drawer"): gt.append((T(m.header.stamp), mat(d.bbox.center.position, d.bbox.center.orientation)))
    t0, t1 = ev["E_PICK_END"], ev["E_PLACE_START"]
    gts = [t for t, _ in grip]; gxs = [x for _, x in grip]; gtt = [t for t, _ in gt]
    for k, v in mk.items():
        for t, m in v:
            if not (t0 <= t <= t1): continue
            h = (m @ HANDLE[k])[:3, 3]
            i = bisect.bisect_left(gts, t)
            if 0 < i < len(gts):
                a, b = gts[i-1], gts[i]; w = (t - a) / (b - a) if b > a else 0; g = gxs[i-1] + w * (gxs[i] - gxs[i-1])
                agg[k]["n"] += 1; agg[k]["far_from_grip"] += int(np.linalg.norm(h - g) >= 0.12)
                # best lag of this sample vs gripper history (latency estimate)
                best = min(np.arange(-0.6, 0.11, 0.02), key=lambda L: np.linalg.norm(h - np.array([np.interp(t + L, gts, [x[j] for x in gxs]) for j in range(3)])))
                lat.append(float(best))
            j = bisect.bisect_left(gtt, t)
            for jj in (j - 1, j):
                if 0 <= jj < len(gt) and abs(gtt[jj] - t) <= 0.05:
                    agg[k]["errs_gt"].append(float(np.linalg.norm(h - (gt[jj][1] @ H_IN_ROOT)[:3, 3]))); break
out = {k: {"samples": v["n"], "frac_ge_0.12_from_gripper": round(v["far_from_grip"] / max(v["n"], 1), 3),
           "gt_err_median": round(float(np.median(v["errs_gt"])), 4) if v["errs_gt"] else None,
           "gt_err_p95": round(float(np.percentile(v["errs_gt"], 95)), 4) if v["errs_gt"] else None, "gt_n": len(v["errs_gt"])} for k, v in agg.items()}
out["best_lag_s_median"] = float(np.median(lat)); out["best_lag_s_p10_p90"] = [float(np.percentile(lat, 10)), float(np.percentile(lat, 90))]
print(json.dumps(out, indent=1))
