"""F2 root-cause analysis. For every run, within [E_PICK_END, E_PLACE_START]:
 - container handle position from TF `drawer_handle` (ArUco perception)
 - gripper position from TF `g_pinch` (controller FK; sim only) or /ee_pose (real)
 - ground-truth container centre (sim only) and ArUco container centre
Computes the handle-gripper distance with the gripper interpolated to the exact
handle stamp (no 0.1 s pairing), the ArUco-vs-GT error, and timing stats.
Output: one JSON line per run to stdout.
Usage: python3 -P f2_analysis.py <run_dir>..."""
import bisect, json, math, sys
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

T = lambda s: s.sec + s.nanosec * 1e-9
H = "drawer-handle"; D = "/scene/drawer"

def interp(ts, xs, t):
    i = bisect.bisect_left(ts, t)
    if i == 0 or i == len(ts): return None, None
    a, b = ts[i-1], ts[i]
    w = (t - a) / (b - a) if b > a else 0.0
    return xs[i-1] + w * (xs[i] - xs[i-1]), max(t - a, b - t)

for run in sys.argv[1:]:
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=f"{run}/bag", storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    ev = {}; handle = []; grip = []; eepose = []; gt = []; aru = []
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == "/bdd/events":
            m = deserialize_message(data, get_message(types[topic])); ev.setdefault(m.uri.rsplit("/",1)[-1], T(m.stamp))
        elif topic == "/tf":
            for tr in deserialize_message(data, get_message(types[topic])).transforms:
                p = tr.transform.translation
                if tr.child_frame_id == "drawer_handle" and tr.header.frame_id == "base_link":
                    handle.append((T(tr.header.stamp), np.array([p.x, p.y, p.z])))
                elif tr.child_frame_id == "g_pinch" and tr.header.frame_id == "base_link":
                    grip.append((T(tr.header.stamp), np.array([p.x, p.y, p.z])))
        elif topic == "/ee_pose":
            m = deserialize_message(data, get_message(types[topic])); p = m.pose.position
            eepose.append((T(m.header.stamp), np.array([p.x, p.y, p.z]), m.header.frame_id))
        elif topic in ("/sim/ground_truth/recognized_objects", "/recognized_objects"):
            m = deserialize_message(data, get_message(types[topic]))
            for d in m.detections:
                if d.id.endswith(D):
                    p = d.bbox.center.position
                    (gt if topic.startswith("/sim") else aru).append((T(m.header.stamp), np.array([p.x, p.y, p.z])))
    t0, t1 = ev.get("E_PICK_END"), ev.get("E_PLACE_START")
    out = {"run": run.split("/runs/")[-1], "scenario": run.split("/")[-4], "window_s": (t1 - t0) if t0 and t1 else None}
    if eepose: out["ee_pose_frame"] = eepose[0][2]
    src = grip if grip else [(t, x) for t, x, _ in eepose]
    out["gripper_source"] = "tf:g_pinch" if grip else ("/ee_pose" if eepose else None)
    hw = [(t, x) for t, x in handle if t0 <= t <= t1]
    out["n_handle_in_window"] = len(hw)
    if len(hw) >= 2:
        dt = np.diff([t for t, _ in hw]); out["handle_dt_median"] = float(np.median(dt)); out["handle_gap_max"] = float(dt.max())
        out["window_coverage_gaps_gt_0.5s"] = float(sum(g for g in dt if g > 0.5))
    if src and hw:
        ts = [t for t, _ in src]; xs = [x for _, x in src]
        ds = []
        for t, x in hw:
            g, _ = interp(ts, xs, t)
            if g is not None: ds.append(float(np.linalg.norm(x - g)))
        ds = np.array(ds)
        if len(ds):
            out.update(dist_n=len(ds), dist_median=float(np.median(ds)), dist_p05=float(np.percentile(ds, 5)),
                       dist_p95=float(np.percentile(ds, 95)), dist_max=float(ds.max()), frac_ge_0p12=float((ds >= 0.12).mean()))
        # lag scan: is the handle pose late (stamp != capture time)?
        lag_res = {}
        for lag in np.arange(-1.0, 0.501, 0.05):
            dl = [float(np.linalg.norm(x - g)) for t, x in hw for g, _ in [interp(ts, xs, t + lag)] if g is not None]
            if dl: lag_res[round(float(lag), 2)] = (float(np.median(dl)), float(np.percentile(dl, 95)), float(np.mean(np.array(dl) >= 0.12)))
        if lag_res:
            best = min(lag_res, key=lambda k: lag_res[k][1])
            out["lag_best_s"] = best; out["lag_best_median_p95_fracfail"] = lag_res[best]; out["lag0"] = lag_res.get(0.0)
        # distance in the first 2 s of the window (container held still after the pick)
        early = [float(np.linalg.norm(x - g)) for t, x in hw if t <= t0 + 2.0 for g, _ in [interp(ts, xs, t)] if g is not None]
        if early: out["dist_first2s_median"] = float(np.median(early))
        # jump size between consecutive handle detections (container moves smoothly with gripper)
        steps = [float(np.linalg.norm(b[1] - a[1])) for a, b in zip(hw, hw[1:])]
        gsteps = []
        for a, b in zip(hw, hw[1:]):
            ga, _ = interp(ts, xs, a[0]); gb, _ = interp(ts, xs, b[0])
            if ga is not None and gb is not None: gsteps.append(float(np.linalg.norm(gb - ga)))
        if steps and gsteps:
            resid = [abs(s - g) for s, g in zip(steps, gsteps)]
            out["handle_step_minus_gripper_step_p95"] = float(np.percentile(resid, 95))
    if gt and aru:
        gts = [t for t, _ in gt]; gxs = [x for _, x in gt]
        errs = [float(np.linalg.norm(x - g)) for t, x in aru if t0 <= t <= t1 for g, _ in [interp(gts, gxs, t)] if g is not None]
        if errs: out.update(aruco_vs_gt_err_median=float(np.median(errs)), aruco_vs_gt_err_max=float(max(errs)), aruco_vs_gt_n=len(errs))
        if src:
            gd = [float(np.linalg.norm(g - interp([t for t, _ in src], [x for _, x in src], t)[0]))
                  for t, g in gt if t0 <= t <= t1 and interp([t for t, _ in src], [x for _, x in src], t)[0] is not None]
            if gd: out.update(gt_center_to_gripper_median=float(np.median(gd)), gt_center_to_gripper_max=float(max(gd)))
    print(json.dumps(out), flush=True)
