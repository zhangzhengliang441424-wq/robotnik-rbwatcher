"""Write RGB and XYZ evidence for a substation inspection ticket."""
from pathlib import Path

import cv2
from cv_bridge import CvBridge
import numpy as np
from sensor_msgs_py.point_cloud2 import read_points_numpy


def save_sample(directory: Path, skill, msg, stamp):
    if skill == "rgb":
        dest = directory / f"photo-{stamp}.png"
        image = CvBridge().imgmsg_to_cv2(msg, desired_encoding="bgr8")
        ok, data = cv2.imencode(".png", image)
        if not ok:
            raise ValueError("PNG encoding failed")
        payload = data.tobytes()
    else:
        dest = directory / f"scan-{stamp}.pcd"
        xyz = read_points_numpy(msg, field_names=["x", "y", "z"], skip_nans=False).reshape(-1, 3)
        points = xyz[np.isfinite(xyz).all(axis=1)].astype("<f4")
        if not len(points):
            raise ValueError("no finite XYZ points")
        header = (f"VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                  f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
                  f"POINTS {len(points)}\nDATA binary\n")
        payload = header.encode("ascii") + points.tobytes()
    temp = dest.with_suffix(".tmp")
    temp.write_bytes(payload)
    temp.replace(dest)
    return dest
