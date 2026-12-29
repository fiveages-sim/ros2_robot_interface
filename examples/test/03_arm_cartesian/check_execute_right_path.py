"""
验证 ROS2RobotInterface.execute_right_path()：直接下发 C16_REEV 右臂配方路径。

execute_right_path() 行为:
    - 调用 Action cartesian_trajectory（arms_ros2_control_msgs/action/CartesianTrajectory），
      left_waypoints 留空，只更新右臂路径，左臂保持原参考轨迹不动。
    - 每个 Pose 由接口包成 PoseStamped，header.frame_id 用传入的 frame_id。
    - trajectory_duration 是整条路径的总时长；<=0 时控制器回退节点参数
      movel_trajectory_duration（臂控 YAML 默认 6s）。
    - 启用 lina_planning 时控制器做 SE(3) 多点自动平滑（默认 movel_trajectory_blend_ratio=0.1），
      途经点不停车；若请求时长小于运动学最小耗时且 movel_auto_extend_duration=true（默认），
      实际时长会被延长。
    - Action 执行完成后返回 success，本脚本再核对末端最终位姿误差。

本脚本流程:
    1. connect()，检查双臂配置、right_arm_handler 与 cartesian_trajectory Action。
    2. 切 HOLD → OCS2。
    3. 按 FIELD_PATH_GROUPS 逐组执行，组间延时 DELAY_BETWEEN_GROUPS_SEC：
       a. mm/度点位 → Pose（frame=arm_base）。
       b. 读右臂当前位姿，与首点不同则插到最前面（保证 C0 连续）。
       c. 按 MAX_STEP_M / MAX_ANGLE_DEG 插值，得到发送给接口的 dense 路点。
       d. execute_right_path(dense, duration, "arm_base")，再用
          wait_until_arrive() 等到位并打印实际耗时 / 位姿误差。
    4. 任一组未到位即切 HOLD 并退出；全部到位后打印汇总。
    5. finally 中切 HOLD 并 disconnect()。

成功判据:
    - 每组 execute_right_path() 返回 success，且右臂在 时长+ARRIVAL_MARGIN_SEC 内到位。
    - 非双臂模式 / 未检测到右臂 target topic / 服务不可用时打印 skip 并正常退出。

前置条件:
    ROS 2 已 source；机器人或仿真在运行；运控提供 cartesian_trajectory Action；
    双臂模式（connect() 后 right_end_effector_target_topic 非空）。

运行:
    .venv/bin/python examples/test/03_arm_cartesian/check_execute_right_path.py

安全说明:
    会走完整 C16_REEV 右臂 5 组配方路径（相邻点位相距数百毫米），左臂保持不动。
    请先在仿真或确认安全的环境运行；结束时切 HOLD 并断开连接。
"""

from __future__ import annotations

import math
import sys
import time

from geometry_msgs.msg import Pose

from ros2_robot_interface import ROS2RobotInterface, ROS2RobotInterfaceConfig
from ros2_robot_interface.utils.quat_pose import euler_rpy_to_quat_xyzw

FRAME_ID = "arm_base"
FSM_HOLD = 2
FSM_OCS2 = 3
FSM_WAIT_SEC = 2.0
POLL_PERIOD_SEC = 0.05
ARRIVAL_MARGIN_SEC = 4.0
DELAY_BETWEEN_GROUPS_SEC = 0.8

# 只跑部分组时填写，例如 [5]；空列表 = 全部
ONLY_PATH_INDEXES: list[int] = []

# 组时长覆盖（秒）：键 = path_index，None = 用配方里的 duration
DURATION_OVERRIDES_SEC: dict[int, float | None] = {
    1: 2.0,
    2: 2.0,
    3: 7.8,
    4: 3.3,
    5: 5.5,
}

# 服务端已具备多点自动平滑，默认直接发送原始示教点（无需客户端加密）
INTERPOLATION_ENABLE = False
MAX_STEP_M = 0.025
MAX_ANGLE_DEG = 4.0
MAX_POINTS_PER_SEGMENT = 200
CURRENT_POSE_TIMEOUT_SEC = 1.0

# recipes/config_c16_reev_right_0626.json → right_path_points_mm_elur（arm_base，mm/度）
# 组 5 末点为固定 Home TCP
FIELD_PATH_GROUPS: list[dict] = [
    {
        "path_index": 1,
        "point_name": "低压加注口盖&高压加注口盖",
        "duration": 2.0,
        "pose_threshold": 0.010,
        "orient_threshold": 1.50,
        "path_points": [
            [421.537253, -362.436101, -191.509615, 23.609725, -77.524028, 176.839085],
            [533.475105, -295.155064, -238.866025, 26.322058, -77.609351, 177.217668],
        ],
    },
    {
        "path_index": 2,
        "point_name": "空调低压管1&2",
        "duration": 2.0,
        "pose_threshold": 0.010,
        "orient_threshold": 1.50,
        "path_points": [
            [428.198848, -285.231718, -160.096029, 73.353949, -64.295767, 128.758227],
            [536.916041, -159.652300, -188.772383, 85.850845, -61.852051, 107.050499],
            [655.555966, -119.579151, -253.370242, 88.450196, -55.481592, 99.292972],
        ],
    },
    {
        "path_index": 3,
        "point_name": "膨胀阀总成",
        "duration": 7.8,
        "pose_threshold": 0.010,
        "orient_threshold": 1.50,
        "path_points": [
            [428.198848, -285.231718, -190.096029, 73.353949, -64.295767, 128.758227],
            [429.190745, -419.172809, -123.149842, 95.249594, -21.469892, 104.432296],
            [561.763379, -404.675404, -195.251797, 95.260972, -21.469372, 104.353811],
            [678.252776, -345.101867, -241.332296, 95.227322, -21.473948, 104.338677],
        ],
    },
    {
        "path_index": 4,
        "point_name": "CHEILLER低压管2&CHEILLER高压管2",
        "duration": 3.3,
        "pose_threshold": 0.010,
        "orient_threshold": 1.50,
        "path_points": [
            [561.763379, -404.675404, -205.251797, 95.260972, -21.469372, 104.353811],
            [606.148224, -365.103357, -208.602692, 95.001781, -24.501161, 86.627575],
            [725.717412, -426.225183, -252.939419, 95.001929, -24.446270, 86.702989],
        ],
    },
    {
        "path_index": 5,
        "point_name": "回位/非检测点（固定Home TCP）",
        "duration": 5.5,
        "pose_threshold": 0.025,
        "orient_threshold": 5.00,
        "path_points": [
            [606.148224, -365.103357, -218.602692, 95.001781, -24.501161, 86.627575],
            [427.509380, -389.833642, -132.123867, 94.968551, -22.510307, 98.449228],
            [396.943000, -351.814000, -72.058000, 9.186946, -76.907392, 172.394721],
        ],
    },
]


def pose_from_mm_deg(point: list[float]) -> Pose:
    """[x, y, z, rx, ry, rz]（mm/度）→ Pose（米/四元数）。"""
    x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg = point
    qx, qy, qz, qw = euler_rpy_to_quat_xyzw(
        math.radians(rx_deg), math.radians(ry_deg), math.radians(rz_deg)
    )
    pose = Pose()
    pose.position.x = x_mm / 1000.0
    pose.position.y = y_mm / 1000.0
    pose.position.z = z_mm / 1000.0
    pose.orientation.x = qx
    pose.orientation.y = qy
    pose.orientation.z = qz
    pose.orientation.w = qw
    return pose


def copy_pose(pose: Pose) -> Pose:
    copied = Pose()
    copied.position.x = float(pose.position.x)
    copied.position.y = float(pose.position.y)
    copied.position.z = float(pose.position.z)
    copied.orientation.x = float(pose.orientation.x)
    copied.orientation.y = float(pose.orientation.y)
    copied.orientation.z = float(pose.orientation.z)
    copied.orientation.w = float(pose.orientation.w)
    return copied


def pose_distance_m(start: Pose, end: Pose) -> float:
    return math.dist(
        (start.position.x, start.position.y, start.position.z),
        (end.position.x, end.position.y, end.position.z),
    )


def pose_angle_deg(start: Pose, end: Pose) -> float:
    def quat(pose: Pose) -> tuple[float, float, float, float]:
        return (
            pose.orientation.x,
            pose.orientation.y,
            pose.orientation.z,
            pose.orientation.w,
        )

    q0, q1 = quat(start), quat(end)
    n0 = math.sqrt(sum(v * v for v in q0)) or 1.0
    n1 = math.sqrt(sum(v * v for v in q1)) or 1.0
    dot = abs(sum(a * b for a, b in zip(q0, q1)) / (n0 * n1))
    return math.degrees(2.0 * math.acos(max(-1.0, min(1.0, dot))))


def interpolate_pose(start: Pose, end: Pose, t: float) -> Pose:
    """位置线性插值 + 姿态 slerp。"""
    pose = Pose()
    pose.position.x = start.position.x + (end.position.x - start.position.x) * t
    pose.position.y = start.position.y + (end.position.y - start.position.y) * t
    pose.position.z = start.position.z + (end.position.z - start.position.z) * t

    q0 = [start.orientation.x, start.orientation.y, start.orientation.z, start.orientation.w]
    q1 = [end.orientation.x, end.orientation.y, end.orientation.z, end.orientation.w]
    n0 = math.sqrt(sum(v * v for v in q0)) or 1.0
    n1 = math.sqrt(sum(v * v for v in q1)) or 1.0
    q0 = [v / n0 for v in q0]
    q1 = [v / n1 for v in q1]
    dot = sum(a * b for a, b in zip(q0, q1))
    if dot < 0.0:
        q1 = [-v for v in q1]
        dot = -dot

    if dot > 0.9995:
        q = [a + (b - a) * t for a, b in zip(q0, q1)]
    else:
        theta_0 = math.acos(max(-1.0, min(1.0, dot)))
        sin_theta_0 = math.sin(theta_0)
        theta = theta_0 * t
        sin_theta = math.sin(theta)
        s0 = math.cos(theta) - dot * sin_theta / sin_theta_0
        s1 = sin_theta / sin_theta_0
        q = [s0 * a + s1 * b for a, b in zip(q0, q1)]

    norm = math.sqrt(sum(v * v for v in q)) or 1.0
    q = [v / norm for v in q]
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
    return pose


def densify_poses(poses: list[Pose]) -> list[Pose]:
    """按 MAX_STEP_M / MAX_ANGLE_DEG 加密路点。"""
    if len(poses) <= 1:
        return [copy_pose(p) for p in poses]

    dense = [copy_pose(poses[0])]
    for start, end in zip(poses, poses[1:]):
        steps = max(
            1,
            math.ceil(pose_distance_m(start, end) / MAX_STEP_M),
            math.ceil(pose_angle_deg(start, end) / MAX_ANGLE_DEG),
        )
        steps = min(steps, MAX_POINTS_PER_SEGMENT - 1)
        for i in range(1, steps + 1):
            dense.append(interpolate_pose(start, end, i / steps))
    return dense


def prepare_poses(
    interface: ROS2RobotInterface, poses: list[Pose], label: str
) -> list[Pose]:
    """当前位姿补到首点前（若不同），再插值。"""
    if not INTERPOLATION_ENABLE:
        print(f"[插值关闭] {label}: {len(poses)} 点")
        return poses

    handler = interface.right_arm_handler
    deadline = time.monotonic() + CURRENT_POSE_TIMEOUT_SEC
    current = None
    while time.monotonic() < deadline:
        current = handler.get_pose()
        if current is not None:
            break
        time.sleep(POLL_PERIOD_SEC)
    if current is None:
        raise RuntimeError("读不到右臂当前位姿，无法插值")

    dist = pose_distance_m(current, poses[0])
    ang = pose_angle_deg(current, poses[0])
    waypoints = [copy_pose(current)] + poses if (dist > 1e-6 or ang > 1e-3) else poses
    dense = densify_poses(waypoints)
    print(
        f"[插值] {label}: 原始{len(poses)} → 下发{len(dense)}点, "
        f"C0差={dist * 1000:.1f}mm/{ang:.2f}deg"
    )
    return dense


def resolve_duration(group: dict) -> float:
    path_index = int(group["path_index"])
    override = DURATION_OVERRIDES_SEC.get(path_index)
    if override is not None:
        return float(override)
    return float(group["duration"])


def wait_fsm(interface: ROS2RobotInterface, target: int, timeout: float) -> bool:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if interface.get_fsm_state() == target:
            return True
        time.sleep(POLL_PERIOD_SEC)
    return False


def run_group(interface: ROS2RobotInterface, group: dict) -> dict:
    path_index = int(group["path_index"])
    name = str(group["point_name"])
    duration_s = resolve_duration(group)
    pose_thr = float(group["pose_threshold"])
    ori_thr = float(group["orient_threshold"])

    poses = [pose_from_mm_deg(p) for p in group["path_points"]]
    print("-" * 70)
    print(
        f"组{path_index}「{name}」: {len(poses)} 点, "
        f"duration={duration_s:.2f}s, tol={pose_thr:.3f}m/{ori_thr:.2f}deg"
    )
    dense = prepare_poses(interface, poses, f"right g{path_index}")

    t0 = time.monotonic()
    ok = interface.execute_right_path(dense, duration_s, FRAME_ID)
    if not ok:
        raise RuntimeError(f"组{path_index} execute_right_path 返回失败")

    wait_result = interface.wait_until_arrive(
        part="right_arm",
        timeout=duration_s + ARRIVAL_MARGIN_SEC,
        poll_period=POLL_PERIOD_SEC,
        arm_pose_threshold=pose_thr,
        arm_orient_threshold=ori_thr,
    )
    elapsed = time.monotonic() - t0
    result = wait_result.get("result") or {}
    arrived = bool(wait_result["arrived"])
    print(
        f"组{path_index} {'到位' if arrived else '超时/未到位'}: "
        f"实际{elapsed:.2f}s / 请求{duration_s:.2f}s | "
        f"位姿误差 {result.get('position_distance', float('inf')) * 1000:.1f}mm / "
        f"{result.get('orientation_angle_deg', float('inf')):.2f}deg"
    )
    if not arrived:
        print("  提示: 若 CartesianTrajectory 的 planned_duration 明显大于请求值，是控制器按")
        print("  movel_auto_extend_duration 延长了总时长，不是请求值本身的问题。")
    return {
        "path_index": path_index,
        "name": name,
        "duration_s": duration_s,
        "elapsed_s": elapsed,
        "arrived": arrived,
        "dense_points": len(dense),
    }


def cleanup(interface: ROS2RobotInterface) -> None:
    try:
        if interface.is_connected:
            print("\n[cleanup] switch to HOLD")
            interface.send_fsm_command(FSM_HOLD)
            time.sleep(0.5)
    except Exception as exc:
        print(f"[cleanup] warn: {exc}")
    finally:
        if interface.is_connected:
            interface.disconnect()
            print("[cleanup] disconnected")


def main() -> int:
    print("=" * 70)
    print("execute_right_path() check — C16_REEV 右臂配方路径")
    print("=" * 70)

    interface = ROS2RobotInterface(ROS2RobotInterfaceConfig())
    interface.connect()
    time.sleep(1.0)

    try:
        if interface.config.right_end_effector_target_topic is None:
            print("skip: 非双臂模式（未检测到右臂 target topic），execute_path 需要双臂配置")
            return 0
        if interface.right_arm_handler is None:
            print("skip: right_arm_handler not initialized")
            return 0
        client = interface.cartesian_trajectory_action_client
        if client is None:
            print("skip: CartesianTrajectory action client not initialized")
            return 0
        if not interface.wait_for_cartesian_trajectory_action_server(timeout=2.0):
            print("skip: CartesianTrajectory action 不可用（运控未启动？）")
            return 0

        print("-" * 70)
        print(f"switch FSM: HOLD({FSM_HOLD}) -> OCS2({FSM_OCS2})")
        interface.send_fsm_command(FSM_HOLD)
        time.sleep(0.3)
        interface.send_fsm_command(FSM_OCS2)
        if not wait_fsm(interface, FSM_OCS2, FSM_WAIT_SEC):
            print(f"skip: FSM 未切换到 OCS2（当前 {interface.get_fsm_state()}）")
            return 0

        selected = [
            g
            for g in FIELD_PATH_GROUPS
            if not ONLY_PATH_INDEXES or int(g["path_index"]) in ONLY_PATH_INDEXES
        ]
        if not selected:
            print("skip: ONLY_PATH_INDEXES 没有选中任何组")
            return 0

        rows = []
        for i, group in enumerate(selected):
            try:
                rows.append(run_group(interface, group))
            except Exception as exc:
                print(f"组{group['path_index']} 失败: {exc}")
                return 1
            if not rows[-1]["arrived"]:
                return 1
            if i < len(selected) - 1:
                time.sleep(DELAY_BETWEEN_GROUPS_SEC)

        print("\n" + "=" * 70)
        print(f"{'组':>3}  {'名称':<28}  {'请求':>6}  {'实际':>6}  {'点数':>4}  结果")
        for row in rows:
            print(
                f"{row['path_index']:>3}  {row['name']:<28}  "
                f"{row['duration_s']:6.2f}  {row['elapsed_s']:6.2f}  "
                f"{row['dense_points']:>4}  {'OK' if row['arrived'] else 'FAIL'}"
            )
        print("done")
        return 0
    finally:
        cleanup(interface)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print("\ninterrupted")
        sys.exit(0)
    except Exception as exc:
        print(f"failed: {exc}", file=sys.stderr)
        import traceback

        traceback.print_exc()
        sys.exit(1)
