"""Bounded graph-snapshot behaviour (startup latency regression tests).

The old discovery loop polled a stable topic count for up to 17 s; ``settle_graph``
must return as soon as the graph is good enough and always honour its deadline.
These tests use a fake node/executor so they run without a ROS graph.
"""

from __future__ import annotations

import time

from ros2_robot_interface.utils import discovery


class FakeNode:
    def __init__(self, snapshots):
        # snapshots: list of (topic, types) lists; the last one repeats.
        self._snapshots = list(snapshots)
        self._index = 0

    def get_topic_names_and_types(self):
        index = min(self._index, len(self._snapshots) - 1)
        self._index += 1
        return self._snapshots[index]

    def count_publishers(self, _topic):
        return 1


class FakeExecutor:
    def __init__(self):
        self.spins = 0

    def spin_once(self, timeout_sec=0.0):
        self.spins += 1


def _topics(*names):
    return [(name, ["std_msgs/msg/String"]) for name in names]


def test_required_topic_returns_immediately():
    node = FakeNode([_topics("/joint_states", "/robot_description")])
    executor = FakeExecutor()

    start = time.perf_counter()
    topics = discovery.settle_graph(
        node,
        executor,
        settle_s=0.5,
        deadline_s=1.0,
        required=("/joint_states",),
    )
    elapsed = time.perf_counter() - start

    assert {name for name, _ in topics} == {"/joint_states", "/robot_description"}
    assert elapsed < 0.05
    assert executor.spins == 0


def test_required_topic_matches_suffix():
    node = FakeNode([_topics("/g1d/joint_states")])

    topics = discovery.settle_graph(
        node,
        None,
        settle_s=0.5,
        deadline_s=1.0,
        required=("/joint_states",),
    )

    assert [name for name, _ in topics] == ["/g1d/joint_states"]


def test_deadline_bounds_wait_when_required_missing():
    node = FakeNode([_topics("/rosout")])
    executor = FakeExecutor()

    start = time.perf_counter()
    discovery.settle_graph(
        node,
        executor,
        settle_s=0.5,
        deadline_s=0.05,
        required=("/joint_states",),
    )
    elapsed = time.perf_counter() - start

    assert 0.04 <= elapsed < 0.5
    assert executor.spins > 0


def test_no_required_waits_only_for_settle_window():
    node = FakeNode([_topics("/a", "/b", "/c")])
    executor = FakeExecutor()

    start = time.perf_counter()
    discovery.settle_graph(node, executor, settle_s=0.02, deadline_s=0.5)
    elapsed = time.perf_counter() - start

    assert 0.015 <= elapsed < 0.4


def test_discover_topics_with_types_reuses_provided_node():
    node = FakeNode([_topics("/joint_states", "/robot_description")])
    executor = FakeExecutor()

    start = time.perf_counter()
    topics = discovery.discover_topics_with_types(
        max_attempts=30,  # legacy parameter: must be ignored
        settle_s=0.01,
        deadline_s=0.1,
        required=("/joint_states",),
        node=node,
        executor=executor,
    )
    elapsed = time.perf_counter() - start

    assert [name for name, _ in topics] == ["/joint_states", "/robot_description"]
    assert elapsed < 0.05


def test_discover_topics_legacy_call_still_works():
    # No ROS graph needed for a fake node; the point is that the old positional
    # ``max_attempts`` argument is accepted without triggering the old 17 s loop.
    node = FakeNode([_topics("/joint_states")])
    executor = FakeExecutor()

    start = time.perf_counter()
    names = discovery.discover_topics(
        30, settle_s=0.01, deadline_s=0.1, node=node, executor=executor
    )
    elapsed = time.perf_counter() - start

    assert names == ["/joint_states"]
    assert elapsed < 0.05
