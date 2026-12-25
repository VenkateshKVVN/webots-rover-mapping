"""Timestamp pairing of front scans, rear scans and poses."""

from __future__ import annotations

import queue
import threading
from collections import OrderedDict
from typing import NamedTuple, TypeVar

from rover_sim.config import SyncConfig
from rover_sim.messages import PoseMsg, ScanMsg

T = TypeVar("T")


class Frame(NamedTuple):
    pose: PoseMsg
    front: ScanMsg
    back: ScanMsg


class FrameSynchronizer:
    """Matches messages by time.

    ``add_*`` is called from the MQTT network thread and ``get`` from the
    mapping thread, so every access to the buffers holds a lock.
    """

    def __init__(self, config: SyncConfig | None = None):
        self.config = config or SyncConfig()
        self._lock = threading.Lock()
        self._poses: OrderedDict[float, PoseMsg] = OrderedDict()
        self._front: OrderedDict[float, ScanMsg] = OrderedDict()
        self._back: OrderedDict[float, ScanMsg] = OrderedDict()
        self._pairs: queue.Queue[tuple[ScanMsg, ScanMsg]] = queue.Queue()
        self.paired = 0
        self.dropped = 0
        self.unmatched_pose = 0

    @property
    def backlog(self) -> int:
        return self._pairs.qsize()

    def _store(self, buffer: OrderedDict[float, T], t: float, item: T) -> None:
        buffer[t] = item
        while len(buffer) > self.config.buffer_len:
            buffer.popitem(last=False)

    @staticmethod
    def _nearest(buffer: OrderedDict[float, T], t: float, tolerance: float) -> float | None:
        if not buffer:
            return None
        key = min(buffer, key=lambda k: abs(k - t))
        return key if abs(key - t) <= tolerance else None

    def add_pose(self, msg: PoseMsg) -> None:
        with self._lock:
            self._store(self._poses, msg.t, msg)

    def add_front(self, msg: ScanMsg) -> None:
        with self._lock:
            key = self._nearest(self._back, msg.t, self.config.pair_tolerance_s)
            if key is None:
                self._store(self._front, msg.t, msg)
            else:
                self._enqueue(msg, self._back.pop(key))

    def add_back(self, msg: ScanMsg) -> None:
        with self._lock:
            key = self._nearest(self._front, msg.t, self.config.pair_tolerance_s)
            if key is None:
                self._store(self._back, msg.t, msg)
            else:
                self._enqueue(self._front.pop(key), msg)

    def _enqueue(self, front: ScanMsg, back: ScanMsg) -> None:
        # Fresh data matters more than complete data: when full, drop the oldest pair.
        if self._pairs.qsize() >= self.config.queue_len:
            try:
                self._pairs.get_nowait()
                self.dropped += 1
            except queue.Empty:
                pass
        self._pairs.put((front, back))
        self.paired += 1

    def get(self, timeout: float) -> Frame | None:
        """Next synchronized frame, or None on timeout or when no pose is close enough."""
        try:
            front, back = self._pairs.get(timeout=timeout)
        except queue.Empty:
            return None
        t = 0.5 * (front.t + back.t)
        with self._lock:
            key = self._nearest(self._poses, t, self.config.pose_tolerance_s)
            pose = self._poses[key] if key is not None else None
        if pose is None:
            self.unmatched_pose += 1
            return None
        return Frame(pose, front, back)
