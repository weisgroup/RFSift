#!/usr/bin/env python
"""Write a "low-texture" copy of a EuRoC bag (RFSift replication): /cam0/image_raw with the contrast
reduced and sensor noise added (a stand-in for the paper's dark / textureless scenes), plus /imu0.

    out = clip(mean + gain * (img - mean) + N(0, noise_sigma)), per image, fixed RNG seed

Usage: make_lowtex_bag.py <in.bag> <out.bag> [gain=0.15] [noise_sigma=2.0]
"""
from __future__ import print_function

import sys

import numpy as np
import rosbag

TOPICS = ['/cam0/image_raw', '/imu0']


def main():
    src, out = sys.argv[1], sys.argv[2]
    gain = float(sys.argv[3]) if len(sys.argv) > 3 else 0.15
    sigma = float(sys.argv[4]) if len(sys.argv) > 4 else 2.0
    rng = np.random.RandomState(0)
    n_img = 0
    with rosbag.Bag(src) as bag_in, rosbag.Bag(out, 'w') as bag_out:
        for topic, msg, t in bag_in.read_messages(topics=TOPICS):
            if topic == '/cam0/image_raw':
                img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step).astype(np.float32)
                mean = img.mean()
                low = mean + gain * (img - mean) + rng.normal(0.0, sigma, img.shape)
                msg.data = np.clip(np.round(low), 0, 255).astype(np.uint8).tobytes()
                n_img += 1
            bag_out.write(topic, msg, t)
    print('[lowtex] %d images: contrast gain %.2f, noise sigma %.1f -> %s' % (n_img, gain, sigma, out))


if __name__ == '__main__':
    main()
