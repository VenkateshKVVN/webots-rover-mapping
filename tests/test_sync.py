import threading

import numpy as np

from rover_sim.config import SyncConfig
from rover_sim.geometry import Pose2D
from rover_sim.messages import PoseMsg, ScanMsg
from rover_sim.sync import FrameSynchronizer


def scan(t):
    return ScanMsg(t, 0.0, 0.1, np.ones(5))


def pose(t):
    return PoseMsg(t, Pose2D(t, 0.0, 0.0))


def test_pairs_in_either_order_with_nearest_pose():
    sync = FrameSynchronizer()
    for t in (0.0, 0.064, 0.128):
        sync.add_pose(pose(t))
    sync.add_front(scan(0.064))
    sync.add_back(scan(0.070))
    sync.add_back(scan(0.128))
    sync.add_front(scan(0.128))
    assert [sync.get(0).pose.t for _ in range(2)] == [0.064, 0.128]


def test_scans_outside_tolerance_do_not_pair():
    sync = FrameSynchronizer()
    sync.add_pose(pose(0.0))
    sync.add_front(scan(0.0))
    sync.add_back(scan(0.064))
    assert sync.get(0) is None
    assert sync.paired == 0


def test_frame_without_a_close_pose_is_counted():
    sync = FrameSynchronizer()
    sync.add_pose(pose(0.0))
    sync.add_front(scan(1.0))
    sync.add_back(scan(1.0))
    assert sync.get(0) is None
    assert sync.unmatched_pose == 1


def test_full_queue_drops_the_oldest_pair():
    sync = FrameSynchronizer(SyncConfig(queue_len=2))
    for t in (0.0, 1.0, 2.0):
        sync.add_pose(pose(t))
        sync.add_front(scan(t))
        sync.add_back(scan(t))
    assert sync.dropped == 1
    assert [sync.get(0).front.t for _ in range(2)] == [1.0, 2.0]


def test_concurrent_producer_and_consumer():
    sync = FrameSynchronizer(SyncConfig(queue_len=10_000))
    count = 3000

    def produce():
        for i in range(count):
            sync.add_pose(pose(float(i)))
            sync.add_front(scan(float(i)))
            sync.add_back(scan(float(i)))

    producer = threading.Thread(target=produce)
    producer.start()
    seen = 0
    while producer.is_alive() or sync.backlog:
        frame = sync.get(0.01)
        seen += frame is not None
    producer.join()
    assert sync.paired == count
    assert seen + sync.unmatched_pose == count
