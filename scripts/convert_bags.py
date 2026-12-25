#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 hudiwens
"""Convert ROS 1 bags into one ROS 2 bag; Coco-LIC reads the camera, the LiDAR and the IMU from one bag.

--topics selects topics, and --start and --duration a window in seconds since the first message of all the bags.
Coco-LIC counts bag_start from the first message of the new bag. If that one is later, because of --topics or --start,
the script prints by how much; subtract it from a bag_start that was chosen for the original bags.
Messages of other types than those of ROS itself, such as those of Livox, are converted by the definitions in the bags.
The library rosbags reads and writes the bags, so ROS is not needed.

usage: python3 scripts/convert_bags.py [--topics /image /points /imu] [--start S] [--duration S] --out OUT IN.bag ...
"""
import argparse
import heapq
import math
from pathlib import Path

from rosbags.rosbag1 import Reader
from rosbags.rosbag2 import StoragePlugin, Writer
from rosbags.typesys import Stores, get_types_from_msg, get_typestore


def nanoseconds(seconds):
    """Rounded like ros::Duration, so that the window is the one that Coco-LIC would choose from the full bags."""
    return math.floor(seconds) * 10 ** 9 + round((seconds - math.floor(seconds)) * 1e9)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--topics", nargs="+", help="default: all topics")
    parser.add_argument("--start", type=float, default=0.0)
    parser.add_argument("--duration", type=float, help="default: up to the end")
    parser.add_argument("--out", type=Path, required=True, help="directory of the new bag")
    parser.add_argument("bags", type=Path, nargs="+")
    args = parser.parse_args()

    store = get_typestore(Stores.ROS2_JAZZY)
    readers = [Reader(path) for path in args.bags]
    try:
        for reader in readers:
            reader.open()
        origin = min(reader.start_time for reader in readers)
        start, first = origin + nanoseconds(args.start), None
        stop = None if args.duration is None else start + nanoseconds(args.duration) + 1
        topics = args.topics or sorted({connection.topic for reader in readers for connection in reader.connections})
        streams, connections, counts = [], {}, dict.fromkeys(topics, 0)
        with Writer(args.out, version=9, storage_plugin=StoragePlugin.MCAP) as writer:
            for reader in readers:
                selected = [connection for connection in reader.connections if connection.topic in counts]
                for connection in selected:
                    if connection.msgtype not in store.types:
                        types = get_types_from_msg(connection.msgdef.data, connection.msgtype)
                        store.register({name: fields for name, fields in types.items() if name not in store.types})
                    if connection.topic not in connections:
                        connections[connection.topic] = writer.add_connection(connection.topic, connection.msgtype,
                                                                              typestore=store)
                if selected:
                    streams.append(reader.messages(selected, start, stop))
            missing = sorted(set(topics) - set(connections))
            if missing:
                raise SystemExit("no messages of " + ", ".join(missing))
            # equal times keep the order of the inputs
            for connection, time, raw in heapq.merge(*streams, key=lambda item: item[1]):
                writer.write(connections[connection.topic], time, store.ros1_to_cdr(raw, connection.msgtype))
                counts[connection.topic] += 1
                first = time if first is None else first
    finally:
        for reader in readers:
            reader.close()
    print("wrote %s: %s" % (args.out, ", ".join("%d x %s" % (count, topic) for topic, count in counts.items())))
    if first is not None and first > origin:
        print("the new bag begins %.9f s after the first message of the inputs" % ((first - origin) / 1e9))


if __name__ == "__main__":
    main()
