"""Print stamp vs bag-receive time for selected TF frames (first/last few), to check
which clock each frame is stamped with. Usage: python3 -P tf_stamp_check.py <bag>"""
import sys, collections
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
seen = collections.defaultdict(list); clock = None
while r.has_next():
    topic, data, trec = r.read_next()
    if topic == "/clock":
        m = deserialize_message(data, get_message(types[topic])); clock = m.clock.sec + m.clock.nanosec * 1e-9
    if topic == "/tf":
        for tr in deserialize_message(data, get_message(types[topic])).transforms:
            st = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
            seen[tr.child_frame_id].append((st, clock))
for k in ("g_pinch", "drawer_handle", "drawer_root", "marker_1", "marker_2"):
    v = seen.get(k, [])
    if v:
        lags = [c - s for s, c in v if c is not None]
        print(k, "n", len(v), "first stamp", round(v[0][0], 3), "sim clock then", v[0][1], "| median(sim_clock - stamp) %.3f s, max %.3f" % (sorted(lags)[len(lags)//2], max(lags)) if lags else "")
