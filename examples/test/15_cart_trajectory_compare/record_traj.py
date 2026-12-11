#!/usr/bin/env python3
import argparse
import os
import signal
import sys
import threading
import time
from datetime import datetime

import rclpy
from rclpy.signals import SignalHandlerOptions

from ros2_robot_interface import ROS2RobotInterface, ROS2RobotInterfaceConfig

RECORD_ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "record_data")


def make_run_dir(root: str) -> str:
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    run_dir = os.path.join(root, stamp)
    suffix = 2
    while os.path.exists(run_dir):
        run_dir = os.path.join(root, f"{stamp}_{suffix}")
        suffix += 1
    return run_dir


def resolve_controller_node(interface: ROS2RobotInterface, override: str | None) -> str:
    if override:
        return override
    return "/ocs2_wbc_controller" if interface.is_wbc else "/ocs2_arm_controller"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="控制 OCS2 / WBC 控制器启停笛卡尔轨迹录制")
    parser.add_argument("-d", "--duration", type=float, default=None, help="定时录制秒数（不传则 Ctrl+C 停止）")
    parser.add_argument("-o", "--output", type=str, default=None, help="输出目录（默认 record_data/<时间戳>）")
    parser.add_argument("--node", type=str, default=None, help="覆盖自动识别的控制器节点名")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    run_dir = os.path.abspath(args.output) if args.output else make_run_dir(RECORD_ROOT)
    stop_event = threading.Event()

    def _on_signal(_signum, _frame):
        stop_event.set()

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    interface = None
    controller_node = None
    record_started = False
    try:
        interface = ROS2RobotInterface(ROS2RobotInterfaceConfig())
        interface.connect()
        controller_node = resolve_controller_node(interface, args.node)
        mode_str = "全身控制 WBC" if interface.is_wbc else "分体控制"
        print(f"控制器节点: {controller_node} ({mode_str})")
        print(f"保存目录  : {run_dir}")

        if not interface.set_node_parameters(controller_node, {"traj_record_dir": run_dir}):
            print("错误: 无法设置 traj_record_dir")
            return 1
        if not interface.set_node_parameters(controller_node, {"traj_record_enabled": True}):
            print("错误: 无法开启 traj_record_enabled")
            return 1
        record_started = True

        if args.duration is not None and args.duration > 0.0:
            print(f"正在录制（{args.duration:.1f}s，按 Ctrl+C 可提前结束）...")
            stop_event.wait(timeout=args.duration)
        else:
            print("正在录制（按 Ctrl+C 停止并落盘）...")
            while not stop_event.is_set():
                stop_event.wait(timeout=0.5)
        return 0
    finally:
        if interface is not None and record_started and controller_node is not None:
            ok = interface.set_node_parameters(controller_node, {"traj_record_enabled": False})
            print(f"\n停止录制并落盘 -> {'OK' if ok else 'FAILED'}: {run_dir}")
            time.sleep(0.2)
        if interface is not None:
            try:
                interface.disconnect()
            except Exception:
                pass
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
