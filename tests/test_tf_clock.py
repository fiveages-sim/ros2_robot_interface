"""Independent TF publisher delays must not look like simulator restarts."""

from types import SimpleNamespace as NS

from ros2_robot_interface.utils.tf_clock import TransformStampTracker, note_stamp_regression


def transform(parent, child, sec):
    return NS(header=NS(frame_id=parent, stamp=NS(sec=sec, nanosec=0)), child_frame_id=child)


def test_interleaved_edges_with_different_delays_do_not_reset():
    tracker = TransformStampTracker()
    for sec in range(100, 110):
        assert not tracker.observe(transform("world", "base", sec))
        assert not tracker.observe(transform("base", "wrist", sec - 5))


def test_restart_on_either_edge_is_detected():
    for parent, child in [("world", "base"), ("base", "wrist")]:
        tracker = TransformStampTracker()
        tracker.observe(transform(parent, child, 100))
        assert tracker.observe(transform(parent, child, 1))
        # Rebuilding the buffer creates a fresh tracker for the new timeline.
        assert not TransformStampTracker().observe(transform(parent, child, 1))


def test_small_packet_reordering_is_tolerated():
    tracker = TransformStampTracker()
    tracker.observe(transform("world", "base", 10))
    assert not tracker.observe(transform("world", "base", 9.5))
    assert tracker.newest_stamp == 10


def test_unset_and_invalid_stamps_do_not_poison_tracking():
    for stamp in [None, NS(), NS(sec=0, nanosec=0), NS(sec=float("nan"), nanosec=0)]:
        assert note_stamp_regression(10, stamp) == (10, False)
    assert not TransformStampTracker().observe(NS())
