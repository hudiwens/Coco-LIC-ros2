# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 hudiwens
"""scripts/convert_bags.py: the window, the order of the messages, and message types that are not part of ROS."""
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
from rosbags.rosbag1 import Writer
from rosbags.rosbag2 import Reader
from rosbags.typesys import Stores, get_types_from_msg, get_typestore

SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "convert_bags.py"
SECOND = 10 ** 9
START = 1700000000 * SECOND
POINT = "uint32 offset_time\nfloat32 x\nfloat32 y\nfloat32 z\nuint8 reflectivity\nuint8 tag\nuint8 line\n"
CLOUD = ("std_msgs/Header header\nuint64 timebase\nuint32 point_num\nuint8 lidar_id\nuint8[3] rsvd\n"
         "livox_ros_driver/CustomPoint[] points\n")


def livox_types():
    return {**get_types_from_msg(POINT, "livox_ros_driver/msg/CustomPoint"),
            **get_types_from_msg(CLOUD, "livox_ros_driver/msg/CustomMsg")}


@pytest.fixture
def bags(tmp_path):
    """An IMU with 10 Hz in one bag, a Livox LiDAR with 5 Hz in another one, which starts 5 ns later."""
    store = get_typestore(Stores.ROS1_NOETIC)
    store.register(livox_types())
    types = store.types

    def header(time):
        stamp = types["builtin_interfaces/msg/Time"](time // SECOND, time % SECOND)
        return types["std_msgs/msg/Header"](7, stamp, "body")

    vector, quaternion = types["geometry_msgs/msg/Vector3"], types["geometry_msgs/msg/Quaternion"]
    with Writer(tmp_path / "imu.bag") as bag:
        connection = bag.add_connection("/imu", "sensor_msgs/msg/Imu", typestore=store)
        for i in range(100):
            time = START + i * SECOND // 10
            message = types["sensor_msgs/msg/Imu"](header(time), quaternion(0.0, 0.0, 0.0, 1.0), np.zeros(9),
                                                   vector(1.0, 2.0, i), np.zeros(9), vector(4.0, 5.0, 6.0), np.zeros(9))
            bag.write(connection, time, store.serialize_ros1(message, message.__msgtype__))
    with Writer(tmp_path / "lidar.bag") as bag:
        connection = bag.add_connection("/livox/lidar", "livox_ros_driver/msg/CustomMsg", typestore=store)
        for i in range(50):
            time = START + 5 + i * SECOND // 5
            points = [types["livox_ros_driver/msg/CustomPoint"](k, i + 0.5, -k, 0.25, 200, 16, k % 6) for k in range(i)]
            message = types["livox_ros_driver/msg/CustomMsg"](header(time), time, len(points), 3,
                                                              np.array([1, 2, 3], np.uint8), points)
            bag.write(connection, time, store.serialize_ros1(message, message.__msgtype__))
    return tmp_path


def convert(directory, *options):
    bags = [str(directory / name) for name in ("lidar.bag", "imu.bag")]
    command = [sys.executable, str(SCRIPT), *options, "--out", str(directory / "out"), *bags]
    print(subprocess.run(command, check=True, stdout=subprocess.PIPE, text=True).stdout)
    store = get_typestore(Stores.ROS2_JAZZY)
    store.register(livox_types())
    with Reader(directory / "out") as bag:
        return [(time, connection.topic, store.deserialize_cdr(raw, connection.msgtype))
                for connection, time, raw in bag.messages()]


def test_window_and_order(bags, capsys):
    messages = convert(bags, "--start", "1", "--duration", "2")
    imu = [(START + i * SECOND // 10, "/imu") for i in range(10, 31)]
    lidar = [(START + 5 + i * SECOND // 5, "/livox/lidar") for i in range(5, 15)]
    assert [message[:2] for message in messages] == sorted(imu + lidar)
    assert "begins 1.000000000 s after" in capsys.readouterr().out


def test_contents(bags, capsys):
    messages = convert(bags)
    assert "begins" not in capsys.readouterr().out
    assert len(messages) == 150
    for time, topic, message in messages:
        assert message.header.stamp.sec * SECOND + message.header.stamp.nanosec == time
        assert message.header.frame_id == "body"
        if topic == "/livox/lidar":
            count = (time - START) // (SECOND // 5)
            assert (message.timebase, message.point_num, message.lidar_id) == (time, count, 3)
            assert [(p.offset_time, p.x, p.y, p.z, p.reflectivity, p.tag, p.line) for p in message.points] == [
                (k, count + 0.5, -k, 0.25, 200, 16, k % 6) for k in range(count)]


def test_selected_topic(bags, capsys):
    assert {topic for _, topic, _ in convert(bags, "--topics", "/livox/lidar")} == {"/livox/lidar"}
    assert "begins 0.000000005 s after" in capsys.readouterr().out
