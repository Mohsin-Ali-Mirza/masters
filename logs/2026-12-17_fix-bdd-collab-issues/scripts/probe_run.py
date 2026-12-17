"""Probe one run bag: events, status structure, TF frames."""
import sys, collections
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

bag = sys.argv[1]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
frames = collections.Counter()
last_status = None; nstatus = 0
while r.has_next():
    topic, data, t = r.read_next()
    if topic in ("/tf", "/tf_static"):
        m = deserialize_message(data, get_message(types[topic]))
        for tr in m.transforms:
            frames[(topic, tr.header.frame_id, tr.child_frame_id)] += 1
    elif topic == "/bdd/events":
        m = deserialize_message(data, get_message(types[topic]))
        print("EVENT", m.stamp.sec + m.stamp.nanosec * 1e-9, m.uri)
    elif topic == "/bdd/status":
        last_status = deserialize_message(data, get_message(types[topic])); nstatus += 1
for k, v in sorted(frames.items()):
    print("TF", k, v)
print("status msgs", nstatus)
for sc in last_status.scenarios:
    print("SCENARIO", sc.representation[:80], "result", sc.result.trinary.value, sc.result.reason)
    print("  bhv", sc.behaviour.result.trinary.value, sc.behaviour.result.reason)
    for f in sc.fluents:
        vals = collections.Counter(x.trinary.value for x in f.trinaries)
        print("  FLUENT", f.uri.split("/")[-1], "n", len(f.trinaries), dict(vals), "result", f.result.trinary.value, "|", f.result.reason[:60])
        if f.trinaries:
            print("     first reason:", f.trinaries[0].reason[:120])
