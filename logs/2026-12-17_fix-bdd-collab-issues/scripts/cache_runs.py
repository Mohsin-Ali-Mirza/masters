"""Step 16: read every recorded bag once and cache the raw signals the follow-up
experiments need (nothing is evaluated here, nothing in the dataset is modified).

Per run, a pickle with:
  events   : {event name: first stamp}
  markers  : {"marker_1"|"marker_2": [(stamp, 4x4 marker pose in base_link)]}
  grip     : [(stamp, 4x4 gripper pose)]  (sim: TF g_pinch; real: /ee_pose)
  gt       : [(stamp, 4x4 GT container-centre pose)]  (sim only)
  ws       : {workspace uri: (xyz, xyzw quat)} from /recognized_objects
Usage: python3 -P cache_runs.py <out_dir> <run_dir>...
"""
import os, pickle, sys
import numpy as np
from scipy.spatial.transform import Rotation as R
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

out_dir, runs = sys.argv[1], sys.argv[2:]
os.makedirs(out_dir, exist_ok=True)
T = lambda s: s.sec + s.nanosec * 1e-9
SCN = "https://secorolab.github.io/models/demos/collab/scene/"
DRAWER = SCN + "drawer"


def mat(p, q):
    m = np.eye(4); m[:3, :3] = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix(); m[:3, 3] = [p.x, p.y, p.z]; return m


for run in runs:
    setting = "real" if "bdd_collab_real" in run else "sim"
    scen = run.split("/")[-4].replace("collab_icra_", "")
    name = f"{setting}__{scen}__{run.split('/')[-1]}"
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=f"{run}/bag", storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    rec = {"run": run, "setting": setting, "scenario": scen, "events": {},
           "markers": {"marker_1": [], "marker_2": []}, "grip": [], "gt": [], "ws": {}}
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == "/bdd/events":
            m = deserialize_message(data, get_message(types[topic])); rec["events"].setdefault(m.uri.rsplit("/", 1)[-1], T(m.stamp))
        elif topic == "/tf":
            for tr in deserialize_message(data, get_message(types[topic])).transforms:
                if tr.header.frame_id != "base_link": continue
                if tr.child_frame_id in rec["markers"]:
                    rec["markers"][tr.child_frame_id].append((T(tr.header.stamp), mat(tr.transform.translation, tr.transform.rotation)))
                elif tr.child_frame_id == "g_pinch":
                    rec["grip"].append((T(tr.header.stamp), mat(tr.transform.translation, tr.transform.rotation)))
        elif topic == "/ee_pose":
            m = deserialize_message(data, get_message(types[topic]))
            rec["grip"].append((T(m.header.stamp), mat(m.pose.position, m.pose.orientation)))
        elif topic == "/sim/ground_truth/recognized_objects":
            m = deserialize_message(data, get_message(types[topic]))
            for d in m.detections:
                if d.id == DRAWER: rec["gt"].append((T(m.header.stamp), mat(d.bbox.center.position, d.bbox.center.orientation)))
        elif topic == "/recognized_objects":
            m = deserialize_message(data, get_message(types[topic]))
            for d in m.detections:
                if d.id != DRAWER and d.id not in rec["ws"]:
                    p, q = d.bbox.center.position, d.bbox.center.orientation
                    rec["ws"][d.id] = ([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])
    for k in ("grip", "gt"): rec[k].sort(key=lambda x: x[0])
    for k in rec["markers"]: rec["markers"][k].sort(key=lambda x: x[0])
    with open(f"{out_dir}/{name}.pkl", "wb") as fh:
        pickle.dump(rec, fh)
    print(name, {k: len(v) for k, v in rec["markers"].items()}, len(rec["grip"]), len(rec["gt"]), list(rec["ws"]), flush=True)
