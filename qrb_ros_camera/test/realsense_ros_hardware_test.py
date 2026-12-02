# Copyright (c) Qualcomm Technologies, Inc. and/or its subsidiaries.
# SPDX-License-Identifier: BSD-3-Clause-Clear
"""Opt-in RealSense ROS/DDS check. Inspect pixels in memory; never save images."""
import argparse
import collections
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time


def check(ok, message):
    if not ok:
        raise RuntimeError(message)


def resources(pid):
    status = Path(f'/proc/{pid}/status').read_text()
    rss = next(int(line.split()[1]) for line in status.splitlines()
               if line.startswith('VmRSS:'))
    return rss, len(list(Path(f'/proc/{pid}/fd').iterdir()))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--serial', required=True)
    parser.add_argument('--seconds', type=int, default=20)
    parser.add_argument('--cycles', type=int, default=2)
    parser.add_argument('--log-dir', type=Path, required=True)
    parser.add_argument('--ros-python-path', default='/opt/ros/jazzy/lib/python3.12/site-packages')
    args = parser.parse_args()
    check(5 <= args.seconds <= 3600 and 1 <= args.cycles <= 10, 'invalid duration/cycles')
    sys.path.append(args.ros_python_path)
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from sensor_msgs.msg import Image, CameraInfo
    from std_msgs.msg import Float64, String

    rclpy.init()
    try:
        for cycle in range(args.cycles):
            node = rclpy.create_node(f'd405_dds_validation_{cycle}')
            counts = [0, 0]
            matches = [0, 0]
            pixels_checked = [0, 0]
            stamps = [[], []]
            pending = [collections.OrderedDict(), collections.OrderedDict()]
            infos = [collections.OrderedDict(), collections.OrderedDict()]
            models = ['', '']
            scales = []
            device_infos = []
            subscriptions = []

            def match(index, stamp):
                if stamp in pending[index] and stamp in infos[index]:
                    check(pending[index].pop(stamp) == infos[index].pop(stamp),
                          'image/CameraInfo frame_id mismatch')
                    matches[index] += 1

            def bound(cache):
                while len(cache) > 120:
                    cache.popitem(last=False)

            def image_callback(message, index):
                expected = 'rgb8' if index == 0 else '16UC1'
                step = 1920 if index == 0 else 1280
                stream = 'color' if index == 0 else 'depth'
                check((message.width, message.height, message.encoding, message.step) ==
                      (640, 480, expected, step), f'{stream}: dimensions/encoding/step mismatch')
                check(len(message.data) == step * 480 and message.is_bigendian == 0,
                      f'{stream}: invalid payload size/endianness')
                check(message.header.frame_id == f'cam0_{stream}_optical_frame', 'bad image frame_id')
                stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
                check(stamp > 0 and (not stamps[index] or stamp > stamps[index][-1]),
                      f'{stream}: nonmonotonic/invalid timestamp')
                if not counts[index] % 30:
                    sample = message.data[::97]
                    check(any(sample), f'{stream}: sampled payload entirely zero')
                    pixels_checked[index] += 1
                counts[index] += 1
                stamps[index].append(stamp)
                pending[index][stamp] = message.header.frame_id
                bound(pending[index])
                match(index, stamp)

            def info_callback(message, index):
                check(message.width == 640 and message.height == 480, 'bad CameraInfo dimensions')
                check(all(math.isfinite(v) for v in list(message.k) + list(message.p) + list(message.d)),
                      'nonfinite CameraInfo')
                check(message.k[0] > 0 and message.k[4] > 0 and message.k[8] == 1,
                      'invalid focal lengths/K')
                check(0 < message.k[2] < 640 and 0 < message.k[5] < 480, 'invalid principal point')
                check(list(message.r) == [1, 0, 0, 0, 1, 0, 0, 0, 1], 'invalid rectification matrix')
                check(message.p[0] == message.k[0] and message.p[5] == message.k[4] and
                      message.p[2] == message.k[2] and message.p[6] == message.k[5], 'K/P mismatch')
                models[index] = message.distortion_model
                stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
                infos[index][stamp] = message.header.frame_id
                bound(infos[index])
                match(index, stamp)

            # About one second of history at 30 fps. With depth 4 each subscriber process dropped its own
            # frames during short stalls, so the gap counts of two subscribers to the same topic disagreed.
            for index, stream in enumerate(('color', 'depth')):
                subscriptions.append(node.create_subscription(Image, f'/cam0_{stream}',
                    lambda msg, i=index: image_callback(msg, i), 30))
                subscriptions.append(node.create_subscription(CameraInfo, f'/cam0_{stream}_camera_info',
                    lambda msg, i=index: info_callback(msg, i), 30))
            fd, path = tempfile.mkstemp(prefix=f'd405_launch_cycle{cycle + 1}.', suffix='.log', dir=args.log_dir)
            print(f'cycle={cycle + 1} launch_log={path}', flush=True)
            with os.fdopen(fd, 'w') as log:
                launch = subprocess.Popen(['ros2', 'launch', 'qrb_ros_camera', 'realsense_launch.py',
                    f'serial_number:={args.serial}'], stdout=log, stderr=subprocess.STDOUT,
                    start_new_session=True)
                try:
                    deadline = time.monotonic() + 35
                    while not all(counts) and time.monotonic() < deadline:
                        check(launch.poll() is None, 'launch exited before receiving frames')
                        rclpy.spin_once(node, timeout_sec=0.1)
                    check(all(counts), 'no dual-stream ROS images within 35 seconds')
                    start = time.monotonic()
                    late_scale = None
                    samples = []
                    next_sample = start + 5
                    while time.monotonic() - start < args.seconds:
                        check(launch.poll() is None, 'launch exited during capture')
                        rclpy.spin_once(node, timeout_sec=0.05)
                        if late_scale is None and time.monotonic() - start > 1:
                            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
                            late_scale = node.create_subscription(Float64, '/cam0_depth_depth_scale',
                                                                  lambda msg: scales.append(msg.data), qos)
                            subscriptions.append(node.create_subscription(
                                String, '/cam0_device_info', lambda msg: device_infos.append(msg.data), qos))
                        if time.monotonic() >= next_sample:
                            children = Path(f'/proc/{launch.pid}/task/{launch.pid}/children').read_text().split()
                            for child in children:
                                cmd = Path(f'/proc/{child}/cmdline').read_bytes()
                                if b'component_container' in cmd:
                                    rss, fds = resources(child)
                                    samples.append((rss, fds))
                                    print(f'cycle={cycle + 1} elapsed={time.monotonic() - start:.1f}s '
                                          f'counts={counts} component_rss_kib={rss} component_fds={fds}', flush=True)
                            next_sample += 5
                    check(all(n > 30 for n in counts) and all(n > 20 for n in matches),
                          'insufficient images or matching CameraInfo headers')
                    # The expected scale is the device's own SDK depth_scale (device_info), not a constant:
                    # D405 reports 0.0001 m per unit and D435I 0.001. Same tolerance as the C++ data test.
                    check(device_infos, 'device_info (SDK depth_scale) missing')
                    sdk_scale = json.loads(device_infos[-1])['depth_scale']
                    check(math.isfinite(sdk_scale) and sdk_scale > 0, 'device_info depth_scale invalid')
                    check(scales and all(abs(v - sdk_scale) <= 1e-4 * sdk_scale for v in scales),
                          f'late-join depth scale {scales} != SDK depth_scale {sdk_scale}')
                    check(all(pixels_checked), 'pixels were not inspected')
                    for index, stream in enumerate(('color', 'depth')):
                        span = (stamps[index][-1] - stamps[index][0]) / 1e9
                        rate = (len(stamps[index]) - 1) / span
                        gaps = sum(b - a > 50_000_000 for a, b in zip(stamps[index], stamps[index][1:]))
                        print(f'cycle={cycle + 1} {stream} received={counts[index]} info_matches={matches[index]} '
                              f'observed_hz={rate:.3f} timestamp_gaps_over_50ms={gaps} '
                              f'pixel_samples={pixels_checked[index]} distortion={models[index]}', flush=True)
                    print(f'cycle={cycle + 1} late_scale={scales} sdk_depth_scale={sdk_scale} '
                          f'resource_samples={samples}', flush=True)
                finally:
                    if launch.poll() is None:
                        os.killpg(launch.pid, signal.SIGINT)
                        try:
                            code = launch.wait(timeout=15)
                        except subprocess.TimeoutExpired:
                            os.killpg(launch.pid, signal.SIGTERM)
                            launch.wait(timeout=5)
                            raise RuntimeError('launch did not stop normally within 15 seconds')
                    else:
                        code = launch.returncode
                    print(f'cycle={cycle + 1} launch_exit={code}', flush=True)
                    node.destroy_node()
                    check(code == 0, f'launch shutdown exit {code}; inspect launch log')
            time.sleep(2)
        print('PASS: real ROS/DDS dual images, CameraInfo headers, sampled pixels, late scale, SIGINT/restart', flush=True)
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
