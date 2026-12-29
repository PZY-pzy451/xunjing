#!/usr/bin/env python3
"""Convert EuRoC MH_01_easy ASL mav0 folder to a ROS1 bag for VINS-Fusion.

Topics written (matching config/euroc/euroc_stereo_imu_config.yaml):
  /cam0/image_raw  sensor_msgs/Image  mono8 752x480
  /cam1/image_raw  sensor_msgs/Image  mono8 752x480
  /imu0            sensor_msgs/Imu   200 Hz
Run under ROS Noetic python:  python3 make_euroc_bag.py <mav0_dir> <out.bag>
"""
import csv
import os
import sys

import cv2
import rosbag
import rospy
from sensor_msgs.msg import Image, Imu


def read_cam(mav0, cam):
    d = os.path.join(mav0, cam, "data")
    rows = []
    # ASL layout: mav0/cam0/data.csv lists files in mav0/cam0/data/
    with open(os.path.join(mav0, cam, "data.csv"), "r") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split(",")
            t = int(parts[0])
            rows.append((t, os.path.join(d, parts[1].strip())))
    return rows


def read_imu(mav0):
    rows = []
    with open(os.path.join(mav0, "imu0", "data.csv"), "r") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            p = line.split(",")
            rows.append((int(p[0]), float(p[1]), float(p[2]), float(p[3]), float(p[4]), float(p[5]), float(p[6])))
    return rows


def stamp(ns):
    return rospy.Time(int(ns // 1000000000), int(ns % 1000000000))


def main():
    mav0, out_bag = sys.argv[1], sys.argv[2]
    cam0 = read_cam(mav0, "cam0")
    cam1 = read_cam(mav0, "cam1")
    imu = read_imu(mav0)
    print(f"cam0={len(cam0)} cam1={len(cam1)} imu={len(imu)}", flush=True)
    # sync check
    n = min(len(cam0), len(cam1))
    mism = sum(1 for i in range(n) if cam0[i][0] != cam1[i][0])
    print(f"cam0/cam1 timestamp mismatch count in first {n}: {mism}", flush=True)

    os.makedirs(os.path.dirname(os.path.abspath(out_bag)), exist_ok=True)
    i0 = i1 = ii = 0
    n0, n1, ni = len(cam0), len(cam1), len(imu)
    written = 0
    with rosbag.Bag(out_bag, "w") as bag:
        while i0 < n0 or i1 < n1 or ii < ni:
            t0 = cam0[i0][0] if i0 < n0 else None
            t1 = cam1[i1][0] if i1 < n1 else None
            ti = imu[ii][0] if ii < ni else None
            candidates = [x for x in (t0, t1, ti) if x is not None]
            t = min(candidates)
            if ti is not None and ti == t:
                _, gx, gy, gz, ax, ay, az = imu[ii]
                m = Imu()
                m.header.stamp = stamp(ti)
                m.header.frame_id = "imu0"
                m.linear_acceleration.x = ax
                m.linear_acceleration.y = ay
                m.linear_acceleration.z = az
                m.angular_velocity.x = gx
                m.angular_velocity.y = gy
                m.angular_velocity.z = gz
                # orientation unknown: mark covariance row 0 invalid per sensor_msgs convention
                m.orientation_covariance[0] = -1.0
                bag.write("/imu0", m, t=stamp(ti))
                ii += 1
                written += 1
            if t0 is not None and t0 == t:
                img = cv2.imread(cam0[i0][1], cv2.IMREAD_GRAYSCALE)
                if img is None:
                    raise RuntimeError("failed to read " + cam0[i0][1])
                h, w = img.shape[:2]
                m = Image()
                m.header.stamp = stamp(t0)
                m.header.frame_id = "cam0"
                m.height, m.width, m.step = h, w, w
                m.encoding = "mono8"
                m.is_bigendian = 0
                m.data = img.tobytes()
                bag.write("/cam0/image_raw", m, t=stamp(t0))
                i0 += 1
                written += 1
            if t1 is not None and t1 == t:
                img = cv2.imread(cam1[i1][1], cv2.IMREAD_GRAYSCALE)
                if img is None:
                    raise RuntimeError("failed to read " + cam1[i1][1])
                h, w = img.shape[:2]
                m = Image()
                m.header.stamp = stamp(t1)
                m.header.frame_id = "cam1"
                m.height, m.width, m.step = h, w, w
                m.encoding = "mono8"
                m.is_bigendian = 0
                m.data = img.tobytes()
                bag.write("/cam1/image_raw", m, t=stamp(t1))
                i1 += 1
                written += 1
            if written % 5000 < 2:
                print(f"written={written} i0={i0} i1={i1} ii={ii}", flush=True)
    print(f"BAG_DONE {out_bag} messages={written} size={os.path.getsize(out_bag)}", flush=True)


if __name__ == "__main__":
    main()
