"""Shared ROS2 robot interface constants."""

# FSM state command values used by controller interfaces.
FSM_HOME = 1
FSM_HOLD = 2
FSM_OCS2 = 3
FSM_MOVEJ = 4
FSM_COMPLIANCE = 5


def is_body_joint_name(joint_name: str) -> bool:
    """Whether a joint belongs to the body group.

    Same rule as ``arms_controller_common::jointNameMatchesCategory(..., "body")``:
    ``lift_joint``, names starting with ``body``, plus ``leg_*``.
    """
    name = joint_name.lower()
    return (
        name == "lift_joint"
        or name.endswith("_lift_joint")
        or name.startswith("body")
        or name.startswith("leg_")
    )


def is_head_joint_name(joint_name: str) -> bool:
    """Whether a joint belongs to the head group.

    Same rule as ``arms_controller_common::jointNameMatchesCategory(..., "head")``:
    names starting with ``head``.
    """
    name = joint_name.lower()
    return name.startswith("head")

