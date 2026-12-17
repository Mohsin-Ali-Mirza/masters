"""Validate marker -> drawer_root offsets on sim bags: compose each recorded
marker TF (base_link -> marker_N) with the derived offset, and compare the
result with the ground-truth container pose at the same stamp (interpolated).
Also does the same for the original marker -> drawer_handle offset vs
GT root * handle-in-root, as a control.
Usage: python3 -P validate_root_offsets.py <run_dir>..."""
import bisect, json, sys
import numpy as np
from scipy.spatial.transform import Rotation as R
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
T = lambda s: s.sec + s.nanosec * 1e-9
def M(o):
    m = np.eye(4); m[:3, :3] = R.from_euler("xyz", o[3:]).as_matrix(); m[:3, 3] = o[:3]; return m
ROOT = {"marker_1": M([-0.065, -0.04, -0.10, -1.5708, 0, 0]), "marker_2": M([0, -0.04, -0.10, 1.5708, 0, -3.14159])}
HANDLE = {"marker_1": M([-0.065, 0, 0.02, -1.5708, 0, 0]), "marker_2": M([0, 0, -0.22, 1.5708, 0, -3.14159])}
H_IN_ROOT = np.eye(4); H_IN_ROOT[:3, 3] = [0, -0.12, 0.04]
for run in sys.argv[1:]:
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=f"{run}/bag", storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    markers = {"marker_1": [], "marker_2": []}; gt = []; ev = {}
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == "/tf":
            for tr in deserialize_message(data, get_message(types[topic])).transforms:
                if tr.child_frame_id in markers and tr.header.frame_id == "base_link":
                    p, q = tr.transform.translation, tr.transform.rotation
                    m = np.eye(4); m[:3, :3] = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix(); m[:3, 3] = [p.x, p.y, p.z]
                    markers[tr.child_frame_id].append((T(tr.header.stamp), m))
        elif topic == "/sim/ground_truth/recognized_objects":
            m = deserialize_message(data, get_message(types[topic]))
            for d in m.detections:
                if d.id.endswith("/scene/drawer"):
                    p, q = d.bbox.center.position, d.bbox.center.orientation
                    g = np.eye(4); g[:3, :3] = R.from_quat([q.x, q.y, q.z, q.w]).as_matrix(); g[:3, 3] = [p.x, p.y, p.z]
                    gt.append((T(m.header.stamp), g))
        elif topic == "/bdd/events":
            m = deserialize_message(data, get_message(types[topic])); ev.setdefault(m.uri.rsplit("/",1)[-1], T(m.stamp))
    gts = [t for t, _ in gt]
    out = {"run": run.split("/")[-1]}
    for name in markers:
        er, eh = [], []
        for t, m in markers[name]:
            if t > ev["E_PICK_START"]: continue   # static scene only: GT is 2 Hz, no interpolation error
            i = bisect.bisect_left(gts, t); i = min(max(i, 0), len(gt) - 1)
            g = gt[i][1]
            er.append(np.linalg.norm((m @ ROOT[name])[:3, 3] - g[:3, 3]))
            eh.append(np.linalg.norm((m @ HANDLE[name])[:3, 3] - (g @ H_IN_ROOT)[:3, 3]))
        if er:
            out[name] = {"n": len(er), "root_err_median": round(float(np.median(er)), 4), "root_err_max": round(float(np.max(er)), 4),
                         "handle_err_median": round(float(np.median(eh)), 4)}
    print(json.dumps(out), flush=True)
