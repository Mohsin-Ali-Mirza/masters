"""Compare ground-truth vs ArUco poses for drawer / wall-ws / robot-ws while
the scene is static (before E_PICK_START) and after E_PLACE_END. Reports the
offset expressed in the GT object's own frame (to detect a definitional
offset such as body-origin vs geometric-centre). Sim runs only.
Usage: python3 -P gt_vs_aruco_static.py <run_dir>..."""
import json, sys
import numpy as np
from scipy.spatial.transform import Rotation as R
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
T = lambda s: s.sec + s.nanosec * 1e-9
for run in sys.argv[1:]:
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=f"{run}/bag", storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    ev = {}; det = {"gt": {}, "aruco": {}}
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == "/bdd/events":
            m = deserialize_message(data, get_message(types[topic])); ev.setdefault(m.uri.rsplit("/",1)[-1], T(m.stamp))
        elif topic in ("/sim/ground_truth/recognized_objects", "/recognized_objects"):
            m = deserialize_message(data, get_message(types[topic])); k = "gt" if topic.startswith("/sim") else "aruco"
            for d in m.detections:
                p = d.bbox.center.position; q = d.bbox.center.orientation
                det[k].setdefault(d.id.rsplit("/",1)[-1], []).append((T(m.header.stamp), np.array([p.x,p.y,p.z]), np.array([q.x,q.y,q.z,q.w]), (d.bbox.size.x, d.bbox.size.y, d.bbox.size.z)))
    out = {"run": run.split("/")[-1], "scenario": run.split("/")[-4]}
    for ent in ("drawer", "wall-ws", "robot-ws"):
        for phase, lo, hi in (("before_pick", -1e18, ev["E_PICK_START"]), ("after_place", ev["E_PLACE_END"], 1e18)):
            g = [x for x in det["gt"].get(ent, []) if lo <= x[0] <= hi]
            a = [x for x in det["aruco"].get(ent, []) if lo <= x[0] <= hi]
            if not g or not a: out[f"{ent}/{phase}"] = None; continue
            gp = np.mean([x[1] for x in g], 0); ap = np.mean([x[1] for x in a], 0)
            rot = R.from_quat(g[-1][2])
            off_local = rot.inv().apply(ap - gp)
            yaw_g = rot.as_euler("xyz", degrees=True)[2]; yaw_a = R.from_quat(a[-1][2]).as_euler("xyz", degrees=True)[2]
            out[f"{ent}/{phase}"] = {"gt": gp.round(4).tolist(), "aruco_minus_gt_world": (ap-gp).round(4).tolist(),
                                     "aruco_minus_gt_in_gt_frame": off_local.round(4).tolist(), "yaw_gt": round(yaw_g,1), "yaw_aruco": round(yaw_a,1),
                                     "gt_bbox": g[-1][3], "aruco_bbox": a[-1][3], "n": [len(g), len(a)]}
    print(json.dumps(out), flush=True)
