#!/usr/bin/env python3
"""Adapter for non-Livox LiDAR bags (used for the Hilti 2022 Hesai PandarXT-32 evaluation).
Republishes a PointCloud2 with:
  * its per-point absolute time field (e.g. Hesai 'timestamp', float64 s) renamed to 'time', which is what
    Onion-LO++'s generic (non-LIVOX) input path reads;
  * optionally points closer than MIN_RANGE m removed (the handheld rig and operator are inside ~1 m;
    the node itself has no range filter).
It also logs each header stamp to <stamps_file>, one line per relayed scan: in the non-LIVOX path the node writes
an uninitialised timestamp (save_timestamp is only set in livox_handler) to results/Onion.txt, and analyze.py restores
the times from this file (one pose per scan, in order).
   time_field_relay.py <in_topic> <out_topic> <src_field> [min_range] [stamps_file]"""
import sys, rospy
import numpy as np
from sensor_msgs.msg import PointCloud2
rospy.init_node('time_field_relay', anonymous=True)
src = sys.argv[3]
min_range = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0
stamps = open(sys.argv[5], 'w') if len(sys.argv) > 5 else None
pub = rospy.Publisher(sys.argv[2], PointCloud2, queue_size=1000)
def cb(m):
    for f in m.fields:
        if f.name == src:
            f.name = 'time'
    if min_range > 0:
        n = m.width * m.height
        raw = np.frombuffer(m.data, dtype=np.uint8).reshape(n, m.point_step)
        off = {f.name: f.offset for f in m.fields}
        xyz = np.stack([raw[:, off[c]:off[c] + 4].copy().view(np.float32)[:, 0] for c in 'xyz'], 1)
        keep = np.isfinite(xyz).all(1) & (np.linalg.norm(xyz, axis=1) >= min_range)
        raw = raw[keep]
        m.data = raw.tobytes(); m.width = int(keep.sum()); m.height = 1; m.row_step = m.width * m.point_step
    if stamps:
        stamps.write('%.9f\n' % m.header.stamp.to_sec()); stamps.flush()
    pub.publish(m)
rospy.Subscriber(sys.argv[1], PointCloud2, cb, queue_size=1000, tcp_nodelay=True)
rospy.spin()
