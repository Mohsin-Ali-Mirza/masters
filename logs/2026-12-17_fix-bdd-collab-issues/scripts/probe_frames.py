"""Print TF parent/child pairs and detection ids for one bag."""
import sys, collections
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
pairs = collections.Counter(); ids = collections.Counter(); shown = 0
while r.has_next():
    topic, data, t = r.read_next()
    if topic in ("/tf", "/tf_static"):
        for tr in deserialize_message(data, get_message(types[topic])).transforms:
            pairs[(topic, tr.header.frame_id, tr.child_frame_id)] += 1
    elif "recognized_objects" in topic:
        m = deserialize_message(data, get_message(types[topic]))
        for d in m.detections:
            ids[(topic, m.header.frame_id, d.id)] += 1
            if shown < 2 and "drawer" in d.id:
                print(topic, d.bbox.center.position); shown += 1
    elif topic == "/obs_policy/container_not_dropped" and shown < 4:
        print("OBSPOL", deserialize_message(data, get_message(types[topic]))); shown += 1
for k, v in sorted(pairs.items()): print(k, v)
for k, v in sorted(ids.items()): print(k, v)
