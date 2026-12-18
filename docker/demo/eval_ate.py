#!/usr/bin/env python
"""ATE of an RFSift/VINS result CSV (vio.csv rows: stamp_ns,x,y,z,qw,qx,qy,qz,...; IMU pose in the
estimator's world frame) against EuRoC ground truth (state_groundtruth_estimate0/data.csv).

Association: nearest GT stamp within 10 ms. Alignment: one rigid SE3 (Horn/Umeyama, no scale).
Also reports the coverage (estimated span / GT span) and the max error.
Usage: eval_ate.py <label> <vio.csv> <gt.csv> [<anchor_true.txt> <anchor_est.txt>]
With the anchor files (x y z, Vicon frame / estimator frame), the anchor estimate is mapped into the
Vicon frame with the same alignment and its error is printed.
Prints a human line and a machine line "EVAL|label|n=..|ate=..|max=..|cover=..".
"""
from __future__ import print_function

import sys

import numpy as np


def load_res(path):
    rows = []
    with open(path) as f:
        for line in f:
            vals = [x for x in line.strip().split(',') if x != '']
            if len(vals) >= 4:
                rows.append([float(x) for x in vals[:4]])
    arr = np.array(rows).reshape(-1, 4)
    return arr[:, 0] * 1e-9, arr[:, 1:4]


def align(est, ref):
    me, mr = est.mean(0), ref.mean(0)
    u, _, vt = np.linalg.svd((ref - mr).T.dot(est - me) / len(est))
    s = np.eye(3)
    if np.linalg.det(u) * np.linalg.det(vt) < 0:
        s[2, 2] = -1
    rot = u.dot(s).dot(vt)
    return rot, mr - rot.dot(me)


def main():
    label, res, gt_path = sys.argv[1], sys.argv[2], sys.argv[3]
    gt = np.loadtxt(gt_path, delimiter=',', comments='#')
    gt_t, gt_p = gt[:, 0] * 1e-9, gt[:, 1:4]
    try:
        t, p = load_res(res)
    except (IOError, ValueError):
        t, p = np.zeros(0), np.zeros((0, 3))
    if len(t) < 10:
        print('[eval] %-22s no trajectory (%d poses)' % (label, len(t)))
        print('EVAL|%s|n=%d|ate=nan|max=nan|cover=0' % (label, len(t)))
        return
    idx = np.clip(np.searchsorted(gt_t, t), 1, len(gt_t) - 1)
    idx = np.where(np.abs(gt_t[idx - 1] - t) < np.abs(gt_t[idx] - t), idx - 1, idx)
    ok = np.abs(gt_t[idx] - t) < 0.01
    est, ref = p[ok], gt_p[idx[ok]]
    rot, trans = align(est, ref)
    err = np.linalg.norm(ref - (rot.dot(est.T).T + trans), axis=1)
    ate = np.sqrt((err ** 2).mean())
    cover = (t[ok][-1] - t[ok][0]) / (gt_t[-1] - gt_t[0])
    if len(sys.argv) > 5:
        try:
            a_true = np.loadtxt(sys.argv[4]).reshape(3)
            a_est = np.loadtxt(sys.argv[5]).reshape(3)
            a_map = rot.dot(a_est) + trans
            print('[eval] %-22s UWB anchor estimate (aligned) %s vs true %s: horizontal error %.2f m'
                  % (label, np.round(a_map, 2), np.round(a_true, 2), np.linalg.norm((a_map - a_true)[:2])))
        except (IOError, ValueError):
            pass
    print('[eval] %-22s poses %5d  ATE %.3f m  max %.3f m  coverage %.0f%%'
          % (label, ok.sum(), ate, err.max(), 100 * cover))
    print('EVAL|%s|n=%d|ate=%.4f|max=%.4f|cover=%.3f' % (label, ok.sum(), ate, err.max(), cover))


if __name__ == '__main__':
    main()
