# Copyright 2026 Ardia Robotics. SPDX-License-Identifier: MIT
"""Exercise idle lifecycle and missing-sensor inputs in an isolated ROS domain."""

import argparse
import json
import os
import signal
import struct
import subprocess
import time
from collections.abc import Callable
from pathlib import Path


def main() -> None:
    import rclpy
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState
    from sensor_msgs.msg import Imu, PointCloud2, PointField
    from std_msgs.msg import String

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--executable", required=True)
    parser.add_argument("--profile", type=Path, required=True)
    parser.add_argument("--log", type=Path, required=True)
    args = parser.parse_args()
    if os.environ.get("ROS_DOMAIN_ID") != "218":
        raise ValueError("Test requires isolated domain 218")
    rclpy.init()
    node = rclpy.create_node("resple_idle_lifecycle_test")
    cloud_pub = node.create_publisher(PointCloud2, "/livox/lidar", 5)
    imu_pub = node.create_publisher(Imu, "/livox/imu", 5)
    timing = []
    node.create_subscription(String, "/resple/processing_timing",
                             lambda msg: timing.append(json.loads(msg.data)), 5)
    client = node.create_client(ChangeState, "/resple/change_state")
    log = args.log.open("w")
    process = subprocess.Popen([
        args.executable, "--ros-args", "-r", "__node:=resple", "--params-file",
        str(args.profile), "-p", "enable_bond:=false",
    ], stdout=log, stderr=subprocess.STDOUT)

    def wait(predicate: Callable[[], bool], timeout: float = 5.0) -> None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if process.poll() is not None:
                raise AssertionError(args.log.read_text())
            rclpy.spin_once(node, timeout_sec=0.01)
            if predicate():
                return
        raise TimeoutError(args.log.read_text())

    transitions = []

    def transition(identifier: int) -> None:
        request = ChangeState.Request()
        request.transition.id = identifier
        start = time.monotonic()
        future = client.call_async(request)
        wait(future.done)
        assert future.result().success, args.log.read_text()
        transitions.append({"transition": identifier, "elapsed_s": time.monotonic() - start})

    def tick(seconds: float, publish: Callable[[], None] | None = None) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if publish:
                publish()
            rclpy.spin_once(node, timeout_sec=0.02)
            assert process.poll() is None, args.log.read_text()

    def cloud_without_imu() -> None:
        msg = PointCloud2()
        now = node.get_clock().now()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = "livox_frame"
        msg.height, msg.width, msg.point_step = 1, 200, 32
        msg.row_step = msg.width * msg.point_step
        for name, offset, datatype in [("x", 0, 7), ("y", 4, 7), ("z", 8, 7),
                                       ("intensity", 12, 7), ("tag", 16, 2),
                                       ("line", 17, 2), ("timestamp", 24, 8)]:
            msg.fields.append(PointField(name=name, offset=offset, datatype=datatype, count=1))
        msg.data = b"".join(struct.pack("<ffffBB6xd", 1.0 + (i % 20) * 0.2,
                                       -1.0 + (i // 20) * 0.2, 0.5, 1.0, 0, 0,
                                       float(now.nanoseconds + (i + 1) * 1000))
                            for i in range(msg.width))
        cloud_pub.publish(msg)

    def imu_without_cloud() -> None:
        msg = Imu()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = "livox_imu"
        msg.linear_acceleration.z = 1.0
        imu_pub.publish(msg)

    try:
        wait(client.service_is_ready, 10.0)
        transition(Transition.TRANSITION_CONFIGURE)
        transition(Transition.TRANSITION_ACTIVATE)
        tick(0.3)
        transition(Transition.TRANSITION_DEACTIVATE)
        transition(Transition.TRANSITION_ACTIVATE)
        wait(lambda: cloud_pub.get_subscription_count() > 0)
        tick(1.2, cloud_without_imu)
        assert sum(row["lidar_frames"] for row in timing) > 0
        assert all(row["updates"] == 0 for row in timing), "No IMU means no initialized estimate"
        transition(Transition.TRANSITION_DEACTIVATE)
        transition(Transition.TRANSITION_ACTIVATE)
        tick(1.2, imu_without_cloud)
        assert all(row["updates"] == 0 for row in timing), "Old lidar queue survived activation"
        start = time.monotonic()
        process.send_signal(signal.SIGINT)
        process.wait(timeout=5)
        assert process.returncode == 0, args.log.read_text()
        print(json.dumps({"passed": True, "transitions": transitions,
                          "sigint_exit_s": time.monotonic() - start,
                          "timing_windows": timing, "hardware_access": False}, indent=2))
    finally:
        if process.poll() is None:
            process.kill()
            process.wait()
        log.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
