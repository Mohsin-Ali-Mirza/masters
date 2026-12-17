"""Extract, for every run in the dataset, the recorded BDD events and the
per-clause trinary timelines from the LAST /bdd/status message of the bag.

Output: results/status/<setting>__<scenario>__<run>.json
Usage: python3 -P extract_status.py <dataset_root> <out_dir>
"""
import collections, glob, json, os, sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

root, out = sys.argv[1], sys.argv[2]
os.makedirs(out, exist_ok=True)
T = lambda s: s.sec + s.nanosec * 1e-9
runs = sorted(glob.glob(f"{root}/bdd_collab_real/*/*/runs/run-*")) + sorted(glob.glob(f"{root}/bdd_collab_sim/*/*/runs/run-*"))
for run in runs:
    parts = run.split("/")
    setting = "real" if "bdd_collab_real" in run else "sim"
    scen = parts[-4].replace("collab_icra_", "")
    name = f"{setting}__{scen}__{parts[-1]}"
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=f"{run}/bag", storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    events, last, tf_children = [], None, collections.Counter()
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == "/bdd/events":
            m = deserialize_message(data, get_message(types[topic]))
            events.append([T(m.stamp), m.uri.rsplit("/", 1)[-1]])
        elif topic == "/bdd/status":
            last = deserialize_message(data, get_message(types[topic]))
        elif topic == "/tf":
            m = deserialize_message(data, get_message(types[topic]))
            for tr in m.transforms:
                tf_children[tr.child_frame_id] += 1
    rec = {"run": run, "setting": setting, "scenario": scen, "events": events,
           "tf_children": dict(tf_children), "topics": sorted(types)}
    if last is not None and last.scenarios:
        sc = last.scenarios[0]
        rec["scenario_result"] = [sc.result.trinary.value, sc.result.reason]
        rec["behaviour_result"] = [sc.behaviour.result.trinary.value, sc.behaviour.result.reason]
        rec["fluents"] = {
            f.uri.rsplit("/", 1)[-1]: {
                "start": T(f.start_time), "end": T(f.end_time),
                "result": [f.result.trinary.value, f.result.reason],
                "trinaries": [[T(x.stamp), x.trinary.value, x.reason] for x in f.trinaries],
            } for f in sc.fluents}
    with open(f"{out}/{name}.json", "w") as fh:
        json.dump(rec, fh)
    print(name, len(events), "events", len(rec.get("fluents", {})), "fluents", flush=True)
