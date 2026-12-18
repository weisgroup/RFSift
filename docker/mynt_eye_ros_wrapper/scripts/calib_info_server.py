#!/usr/bin/env python
"""Stand-in for the MYNT EYE S device service /mynteye/get_info (RFSift replication only).

RFSift's parameter reader (vins_estimator/src/estimator/mynt_eye_ros_wrapper/get_calib_info.cpp)
asks the camera driver for IMG_INTRINSICS (10) and IMG_EXTRINSICS_RTOL (11) as JSON and writes them
to device_params_{left,right}.yaml next to the config file. Without a device it falls back to the
authors' own MYNT EYE intrinsics. This server answers from a camodocs PINHOLE yaml instead, so a
public dataset (EuRoC cam0) can be used with the RFSift code path.

Private ROS params: ~left_yaml, ~right_yaml (camodocs PINHOLE yaml files).
"""
import json

import cv2
import rospy
from mynt_eye_ros_wrapper.srv import GetInfo, GetInfoResponse


def pinhole(path):
    fs = cv2.FileStorage(path, cv2.FILE_STORAGE_READ)
    dist = fs.getNode('distortion_parameters')
    proj = fs.getNode('projection_parameters')
    out = {
        'width': int(fs.getNode('image_width').real()),
        'height': int(fs.getNode('image_height').real()),
        'fx': proj.getNode('fx').real(), 'fy': proj.getNode('fy').real(),
        'cx': proj.getNode('cx').real(), 'cy': proj.getNode('cy').real(),
        'coeffs': [dist.getNode(k).real() for k in ('k1', 'k2', 'p1', 'p2')] + [0.0],
    }
    fs.release()
    return out


def main():
    rospy.init_node('mynteye_calib_info')
    left = pinhole(rospy.get_param('~left_yaml'))
    right = pinhole(rospy.get_param('~right_yaml', rospy.get_param('~left_yaml')))
    answers = {
        10: json.dumps({'calib_model': 'pinhole', 'left': left, 'right': right}),
        11: json.dumps({'rotation': [1, 0, 0, 0, 1, 0, 0, 0, 1], 'translation': [0, 0, 0]}),
    }

    def handle(req):
        rospy.loginfo('get_info key %d', req.key)
        return GetInfoResponse(answers.get(req.key, 'null'))

    rospy.Service('/mynteye/get_info', GetInfo, handle)
    rospy.loginfo('serving /mynteye/get_info: fx=%.2f fy=%.2f cx=%.2f cy=%.2f',
                  left['fx'], left['fy'], left['cx'], left['cy'])
    rospy.spin()


if __name__ == '__main__':
    main()
