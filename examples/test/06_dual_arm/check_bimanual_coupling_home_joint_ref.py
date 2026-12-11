#!/usr/bin/env python3

import argparse
import os
import sys
import time
from datetime import datetime

from geometry_msgs.msg import Point, Pose, Quaternion

from ros2_robot_interface import (
    FSM_HOLD,
    FSM_HOME,
    FSM_OCS2,
    ROS2RobotInterface,
    ROS2RobotInterfaceConfig,
)

DEFAULT_HOME_DURATION = 3.0
DEFAULT_RECORD_ROOT = os.path.abspath(
    os.path.join(
        os.path.dirname(os.path.abspath(__file__)),
        "..",
        "15_cart_trajectory_compare",
        "record_data",
    )
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Test dual-arm coupling with HOME joint reference OFF/ON"
    )
    parser.add_argument(
        "--home-joint",
        choices=("both", "off", "on"),
        default="both",
        help="Run mode: both (off then on), off, or on (default: both)",
    )
    parser.add_argument("--dx", type=float, default=0.3, help="X offset in meters (default: 0.3)")
    parser.add_argument("--dy", type=float, default=0.0, help="Y offset in meters (default: 0.0)")
    parser.add_argument("--dz", type=float, default=0.5, help="Z offset in meters (default: 0.5)")
    parser.add_argument(
        "--movel-duration",
        type=float,
        default=4.0,
        help="Move duration in seconds (default: 4.0)",
    )
    parser.add_argument(
        "--wait",
        type=float,
        default=None,
        help="Total wait time after target publish in seconds (default: movel_duration + 3.0)",
    )
    parser.add_argument(
        "--home-extra-wait",
        type=float,
        default=1.0,
        help="Extra settle wait after home_duration in seconds (default: 1.0)",
    )
    parser.add_argument(
        "--no-record",
        action="store_true",
        help="Disable controller TrajectoryRecorder",
    )
    parser.add_argument(
        "--record-dir",
        type=str,
        default=None,
        help="Output directory override (default: 15_cart_trajectory_compare/record_data/<stamp>_home_joint_<off|on>)",
    )
    return parser.parse_args()


def offset_pose(source: Pose, dx: float, dy: float, dz: float) -> Pose:
    return Pose(
        position=Point(
            x=source.position.x + dx,
            y=source.position.y + dy,
            z=source.position.z + dz,
        ),
        orientation=Quaternion(
            x=source.orientation.x,
            y=source.orientation.y,
            z=source.orientation.z,
            w=source.orientation.w,
        ),
    )


def resolve_controller_node(interface: ROS2RobotInterface) -> str:
    if interface.arm_controller:
        return interface.arm_controller
    return "/ocs2_wbc_controller" if interface.is_wbc else "/ocs2_arm_controller"


def read_home_duration(interface: ROS2RobotInterface, controller_node: str) -> float:
    try:
        for param in interface.list_node_parameters(controller_node):
            if param.get("name") == "home_duration" and param.get("value") is not None:
                value = float(param["value"])
                if value > 0.0:
                    return value
    except Exception as exc:
        print(f"[warn] failed to read home_duration from {controller_node}: {exc}")
    return DEFAULT_HOME_DURATION


def make_record_dir(
    home_joint_mode: str,
    stamp: str,
    override: str | None,
    multi_round: bool,
) -> str:
    if override:
        base = os.path.abspath(override)
        if multi_round:
            base = f"{base}_home_joint_{home_joint_mode}"
    else:
        base = os.path.join(DEFAULT_RECORD_ROOT, f"{stamp}_home_joint_{home_joint_mode}")
    candidate = base
    suffix = 2
    while os.path.exists(candidate):
        candidate = f"{base}_{suffix}"
        suffix += 1
    return candidate


def run_round(
    interface: ROS2RobotInterface,
    controller_node: str,
    home_wait: float,
    home_joint_mode: str,
    args: argparse.Namespace,
    stamp: str,
    wait_sec: float,
    multi_round: bool,
) -> bool:
    home_joint_cmd = "HOME_JOINT_ON" if home_joint_mode == "on" else "HOME_JOINT_OFF"
    recording_started = False
    record_dir: str | None = None

    print("=" * 70)
    print(f"round: {home_joint_cmd}")
    print("=" * 70)

    try:
        print("step 1: HOLD -> HOME (home_1)")
        interface.send_fsm_command(FSM_HOLD)
        interface.send_fsm_command(FSM_HOME)
        time.sleep(home_wait)

        print("step 2: HOLD -> OCS2")
        interface.send_fsm_command(FSM_HOLD)
        interface.send_fsm_command(FSM_OCS2)

        print(f"step 3: mode commands -> {home_joint_cmd}, ARMS_COUPLED")
        interface.send_mode_command(home_joint_cmd)
        interface.send_mode_command("ARMS_COUPLED")
        if interface.is_wbc:
            if not interface.wait_until_mode_commands_applied(
                [home_joint_cmd, "ARMS_COUPLED"], timeout=5.0
            ):
                print(f"error: mode commands not confirmed: {home_joint_cmd}, ARMS_COUPLED")
                return False
        else:
            time.sleep(0.3)

        left_current = interface.left_arm_handler.get_pose()
        right_current = interface.right_arm_handler.get_pose()
        if left_current is None or right_current is None:
            print("error: cannot read current arm poses")
            return False

        frame_id = interface.left_arm_handler.get_frame_id() or "arm_base"
        left_target = offset_pose(left_current, args.dx, args.dy, args.dz)
        right_target = offset_pose(right_current, args.dx, args.dy, args.dz)

        if not args.no_record:
            record_dir = make_record_dir(home_joint_mode, stamp, args.record_dir, multi_round)
            if not interface.set_node_parameters(controller_node, {"traj_record_dir": record_dir}):
                print(f"error: failed to set traj_record_dir={record_dir}")
                return False
            if not interface.set_node_parameters(controller_node, {"traj_record_enabled": True}):
                print("error: failed to enable traj_record_enabled")
                return False
            recording_started = True
            print(f"recording enabled -> {record_dir}")

        print(
            f"step 4: send dual-arm target offset=({args.dx}, {args.dy}, {args.dz}), "
            f"frame_id={frame_id}, movel_duration={args.movel_duration:.2f}s, wait={wait_sec:.2f}s"
        )
        interface.send_dual_arm_target_stamped(
            left_target,
            right_target,
            frame_id=frame_id,
            movel_duration=args.movel_duration,
        )
        time.sleep(wait_sec)
        return True
    finally:
        if recording_started and interface.is_connected:
            try:
                ok = interface.set_node_parameters(
                    controller_node, {"traj_record_enabled": False}
                )
                print(f"recording stopped -> {'OK' if ok else 'FAILED'}: {record_dir}")
                time.sleep(0.2)
            except Exception as exc:
                print(f"[warn] failed to stop recording: {exc}")


def cleanup(interface: ROS2RobotInterface) -> None:
    try:
        if interface.is_connected:
            print("[cleanup] switch to HOLD")
            interface.send_fsm_command(FSM_HOLD)
            time.sleep(0.5)
    except Exception as exc:
        print(f"[cleanup] warn: failed to switch HOLD: {exc}")
    finally:
        try:
            interface.disconnect()
            print("[cleanup] disconnected")
        except Exception as exc:
            print(f"[cleanup] warn: failed to disconnect: {exc}")


def main() -> int:
    args = parse_args()
    wait_sec = args.wait if args.wait is not None else args.movel_duration + 3.0
    modes = ("off", "on") if args.home_joint == "both" else (args.home_joint,)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")

    interface = ROS2RobotInterface(ROS2RobotInterfaceConfig())
    interface.connect()
    time.sleep(1.0)

    try:
        if (
            interface.config.right_end_effector_target_topic is None
            or interface.left_arm_handler is None
            or interface.right_arm_handler is None
        ):
            print("skip: dual-arm only")
            return 0

        controller_node = resolve_controller_node(interface)
        home_duration = read_home_duration(interface, controller_node)
        home_wait = home_duration + args.home_extra_wait
        print(
            f"controller={controller_node}, is_wbc={interface.is_wbc}, "
            f"home_duration={home_duration:.2f}s, home_wait={home_wait:.2f}s, "
            f"modes={list(modes)}, record={not args.no_record}"
        )

        for mode in modes:
            if not run_round(
                interface,
                controller_node,
                home_wait,
                mode,
                args,
                stamp,
                wait_sec,
                len(modes) > 1,
            ):
                return 1
        return 0
    finally:
        cleanup(interface)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print("\ninterrupted by user")
        sys.exit(1)
    except Exception as exc:
        print(f"\nfailed: {exc}")
        import traceback

        traceback.print_exc()
        sys.exit(1)
