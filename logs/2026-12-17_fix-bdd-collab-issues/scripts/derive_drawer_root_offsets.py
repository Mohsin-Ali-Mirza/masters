"""Derive marker -> drawer_root (container centre) offsets from the configured
marker -> drawer_handle offsets and the scene model's handle-in-drawer pose
(drawer-handle = drawer-root * T(0, -0.12, 0.04), no rotation).
Same convention as aruco_perception.utils.offset_transform (scipy 'xyz')."""
import numpy as np
from scipy.spatial.transform import Rotation as R
def T(o):
    m = np.eye(4); m[:3, :3] = R.from_euler("xyz", [o["roll"], o["pitch"], o["yaw"]]).as_matrix(); m[:3, 3] = [o["x"], o["y"], o["z"]]; return m
handle_in_root = np.eye(4); handle_in_root[:3, 3] = [0.0, -0.12, 0.04]
root_in_handle = np.linalg.inv(handle_in_root)
configs = {
 "sim":  {"marker_handle": dict(x=-0.065, y=0.0, z=0.02, roll=-1.5708, pitch=0.0, yaw=0.0),
          "marker_back":   dict(x=0.0, y=0.0, z=-0.22, roll=1.5708, pitch=0.0, yaw=-3.14159)},
 "real": {"marker_handle": dict(x=0.0575, y=0.0, z=0.02, roll=-1.5708, pitch=0.0, yaw=0.0),
          "marker_back":   dict(x=0.0, y=0.0, z=-0.22, roll=1.5708, pitch=0.0, yaw=-3.14159)},
}
for name, cfg in configs.items():
    for marker, o in cfg.items():
        m = T(o) @ root_in_handle
        rpy = R.from_matrix(m[:3, :3]).as_euler("xyz")
        print(name, marker, "x=%.4f y=%.4f z=%.4f roll=%.4f pitch=%.4f yaw=%.4f" % (*m[:3, 3], *rpy))
