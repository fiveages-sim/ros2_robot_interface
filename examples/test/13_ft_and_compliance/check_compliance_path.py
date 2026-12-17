"""先回到 HOME、再进入 COMPLIANCE、设置 Z 轴力控，并通过 Action 按直线走完三点路点示例。

运行前请确认六维力传感器/零力校准及周边环境安全。
脚本会先调用 `send_fsm_command(FSM_HOME)` 回到 HOME 位姿并等待 `--home-wait` 秒，
再调用 `enter_compliance()` 并设置 Z 轴为力控轴（`Fz = --force-z`，默认 `0.0` N），
然后向左臂提交预置的 3 个 `arm_base` 直线路点；加 `--dry-run` 时仅回 HOME、进 COMPLIANCE、
设置力控轴并检查服务端，不下发轨迹运动。

运行:
    cd /home/fiveages/dev_ws/fa-py-libraries
    uv run python ros2_robot_interface/examples/test/13_ft_and_compliance/check_compliance_path.py --dry-run
    uv run python ros2_robot_interface/examples/test/13_ft_and_compliance/check_compliance_path.py
"""

import argparse
import time

from geometry_msgs.msg import Point, Pose, Quaternion

from ros2_robot_interface import FSM_HOME, ROS2RobotInterface, ROS2RobotInterfaceConfig

DEFAULT_WAYPOINTS = (
    # Waypoint 1
    (
        (0.36568784130025545, 0.469287155753321, -0.46692206467773745),
        (0.715170208913574, 0.0011421878871052196, 0.6989411101012148, -0.0034047466612071487),
    ),
    # Waypoint 2
    (
        (0.37080485674018526, 0.6647994516835143, -0.19049978239035695),
        (0.7150488166815928, 0.0011065836959433413, 0.6990653606680685, -0.003403931374360527),
    ),
    # Waypoint 3
    (
        (0.3727469593794044, 0.25451221256872125, -0.4903224792804912),
        (0.709799794250893, 0.001113226304996926, 0.7043972438115688, -0.0027451264541106355),
    ),
)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arm", choices=["left", "right"], default="left")
    parser.add_argument("--frame", default="arm_base")
    parser.add_argument("--speed", type=float, default=0.05)
    parser.add_argument("--accel", type=float, default=0.1)
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--blend-radius", type=float, default=0.0)
    parser.add_argument("--loops", type=int, default=1)
    parser.add_argument("--home-wait", type=float, default=5.0, help="Seconds to wait after FSM_HOME (default: 5.0)")
    parser.add_argument("--force-z", type=float, default=0.0, help="Target Z-axis force Fz in N (default: 0.0)")
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Only enter COMPLIANCE, set Z-axis force control, and check server without executing path",
    )
    args = parser.parse_args()

    poses = [
        Pose(
            position=Point(x=px, y=py, z=pz),
            orientation=Quaternion(x=qx, y=qy, z=qz, w=qw),
        )
        for (px, py, pz), (qx, qy, qz, qw) in DEFAULT_WAYPOINTS
    ]
    kinds = [0] * len(poses)

    robot = ROS2RobotInterface(ROS2RobotInterfaceConfig())
    try:
        robot.connect()
        client = robot.compliance_path_action_client
        if client is None:
            raise SystemExit("Missing ExecuteCompliancePath in arms_ros2_control_msgs")
        robot.send_fsm_command(FSM_HOME)
        print("Sent FSM_HOME")
        if args.home_wait > 0:
            time.sleep(args.home_wait)
        robot.enter_compliance()
        print("Entered COMPLIANCE")
        if not client.wait_for_server(timeout_sec=5.0):
            raise SystemExit("Server unavailable; check namespace and COMPLIANCE state")
        print("COMPLIANCE path server ready")
        robot.set_compliance_force(
            [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, args.force_z, 0.0, 0.0, 0.0],
        )
        print(f"Set Z-axis force control (Fz={args.force_z} N)")

        if args.dry_run:
            print("Dry-run passed; goal not sent")
            return

        result = robot.execute_compliance_path_action(
            args.arm,
            poses,
            frame_id=args.frame,
            kinds=kinds,
            speed=args.speed,
            accel=args.accel,
            blend_radius=args.blend_radius,
            duration=args.duration,
            loops=args.loops,
            feedback_callback=lambda f: print(
                f"feedback: state={f.state} elapsed={f.elapsed:.2f} total={f.total:.2f} progress={f.progress:.3f}"
            ),
        )
        print(
            f"result: success={result.success} state={result.state} "
            f"message={result.message!r} elapsed={result.elapsed:.3f}"
        )
        if not result.success:
            raise SystemExit(1)
    finally:
        robot.disconnect()


if __name__ == "__main__":
    main()
