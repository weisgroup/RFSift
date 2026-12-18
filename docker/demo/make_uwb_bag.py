#!/usr/bin/env python
"""Simulate a Nooploop LinkTrack AoA anchor/tag pair from EuRoC ground truth (RFSift replication).

Writes nlink_parser/LinktrackAoaNodeframe0 messages on /nlink_linktrack_aoa_nodeframe0, the topic and
fields read by vins_estimator/src/rosNodeTest.cpp (node[0].dis [m], node[0].angle [deg],
node[0].fpRssi [dBm], rosTime [s]). The measurement model is the one of RFSift's WirelessFactor:
    p_tag = p_anchor + R_anchor * dis * (cos(angle), sin(angle), 0)
i.e. a planar AoA in the anchor frame plus a 3D range, with the anchor at the mean flight height
(RFSift fixes the anchor's z to the height of the estimator's origin, i.e. the anchor is assumed at
the MAV's initial height: "move the MAV around at the same height as the UWB anchor").

Usage: make_uwb_bag.py <groundtruth data.csv> <out.bag> [rate_hz] [range_sigma_m] [aoa_sigma_deg]
The anchor is placed 2 m beyond the trajectory's -y edge at the MAV's initial height, facing +y;
its position is also written to <out.bag>.anchor.txt. Messages are written into the
bag 20 ms before their rosTime so the estimator always finds a sample at or after each image stamp.
"""
from __future__ import print_function

import math
import sys

import numpy as np
import rosbag
import rospy
from nlink_parser.msg import LinktrackAoaNode0, LinktrackAoaNodeframe0


def main():
    gt_csv, out = sys.argv[1], sys.argv[2]
    rate = float(sys.argv[3]) if len(sys.argv) > 3 else 50.0
    sig_r = float(sys.argv[4]) if len(sys.argv) > 4 else 0.05
    sig_a = float(sys.argv[5]) if len(sys.argv) > 5 else 2.0
    gt = np.loadtxt(gt_csv, delimiter=',', comments='#')
    t, p = gt[:, 0] * 1e-9, gt[:, 1:4]
    anchor = np.array([p[:, 0].mean(), p[:, 1].min() - 2.0, p[0, 2]])
    yaw = math.pi / 2.0
    rot_t = np.array([[math.cos(yaw), math.sin(yaw), 0.0],
                      [-math.sin(yaw), math.cos(yaw), 0.0],
                      [0.0, 0.0, 1.0]])  # R_anchor^T
    rng = np.random.RandomState(0)
    # start 5 s before the first GT sample (MAV at rest; position clamped) so early images find UWB data
    stamps = np.arange(t[0] - 5.0, t[-1], 1.0 / rate)
    pos = np.stack([np.interp(stamps, t, p[:, k]) for k in range(3)], 1)
    d = (pos - anchor).dot(rot_t.T)
    dis = np.linalg.norm(d, axis=1) + rng.normal(0.0, sig_r, len(stamps))
    ang = np.degrees(np.arctan2(d[:, 1], d[:, 0])) + rng.normal(0.0, sig_a, len(stamps))
    with rosbag.Bag(out, 'w') as bag:
        for k, s in enumerate(stamps):
            m = LinktrackAoaNodeframe0()
            m.role, m.id = 2, 0
            m.rosTime = s
            n = LinktrackAoaNode0()
            n.role, n.id = 1, 0
            n.dis, n.angle, n.fpRssi, n.rxRssi = dis[k], ang[k], -80.0, -78.0
            m.node.append(n)
            bag.write('/nlink_linktrack_aoa_nodeframe0', m, rospy.Time.from_sec(s - 0.02))
    np.savetxt(out + '.anchor.txt', anchor[None], fmt='%.4f')
    print('[uwb] anchor (Vicon frame) %.2f %.2f %.2f, yaw 90 deg; %d msgs at %.0f Hz; '
          'range %.2f..%.2f m, AoA %.1f..%.1f deg; noise %.3f m / %.1f deg -> %s'
          % (anchor[0], anchor[1], anchor[2], len(stamps), rate, dis.min(), dis.max(),
             ang.min(), ang.max(), sig_r, sig_a, out))


if __name__ == '__main__':
    main()
