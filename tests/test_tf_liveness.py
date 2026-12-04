"""TF liveness must be scoped to one robot's own frames.

In a shared ``/tf`` graph (multiple robots in the root namespace), another
robot's transforms must not make a stopped robot look alive; otherwise the
visualizer never prunes it.
"""

from __future__ import annotations

from ros2_robot_interface.ros_interface import ROS2RobotInterface


def _interface() -> ROS2RobotInterface:
    iface = object.__new__(ROS2RobotInterface)
    iface.tf_last_msg_time = 0.0
    iface.tf_frame_last_time = {}
    return iface


def test_note_tf_message_records_global_and_per_frame_times():
    iface = _interface()
    iface._note_tf_message("left_link")
    assert iface.tf_last_msg_time > 0.0
    assert iface.tf_frame_last_time["left_link"] == iface.tf_last_msg_time


def test_robot_scoped_tf_liveness_ignores_other_robots():
    iface = _interface()
    iface._note_tf_message("other_robot_link")
    assert iface.get_last_tf_time({"own_link"}) == 0.0
    assert iface.get_last_tf_time({"other_robot_link"}) > 0.0
    # No frame filter keeps the historical global behavior.
    assert iface.get_last_tf_time() > 0.0
