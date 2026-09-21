# =============================================================================
#  sentry.launch.py —— 哨兵上位机总启动
#
#  节点依赖关系（都是通过 ROS2 话题解耦的，可以单独启停）：
#
#    sentry_bridge ──/sentry/imu───────────> imu_ekf
#                  ──/sentry/motors────────> chassis / gimbal / shoot
#                  ──/sentry/remote_control─> chassis / gimbal / shoot
#                  ──/sentry/referee/rx─────> referee
#                  <─/sentry/{chassis,gimbal,shoot}/motor_commands
#                  <─/sentry/referee/tx───── sentry_ui
#
#  用法：
#    ros2 launch sentry_bringup sentry.launch.py
#    ros2 launch sentry_bringup sentry.launch.py enabled:=bridge,imu,referee   # 只启部分
# =============================================================================
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('sentry_bringup')
    # ⚠️ 参数文件按**节点名**取段：sentry.yaml 里的 sentry_bridge / imu_ekf / ...
    #    必须和下面 nodes 表里 name= 算出的最终节点名逐字一致，否则那一段静默失效。
    #    本文件对每个节点都传同一个 params_file，只有名字对上的那一段会被应用。
    default_params = os.path.join(bringup_share, 'config', 'sentry.yaml')

    params_file = LaunchConfiguration('params_file')
    log_level = LaunchConfiguration('log_level')
    enabled = LaunchConfiguration('enabled')

    # docker/.env 里的 SENTRY_BOARD_SERIAL 之前是个空操作：没有任何代码读它。
    # 这里把它映射到 bridge 的 ROS 参数 board_serial，多 C 板时才真正能选板。
    #
    # ⚠️ 只在 env 非空时才拼进 overrides。
    #    之前是无条件塞空的 board_serial，env 没设时会把 sentry.yaml 里手填的
    #    board_serial 静默覆盖成空串 —— 典型的"yaml 改了没效果"。
    board_serial = os.environ.get('SENTRY_BOARD_SERIAL', '').strip()
    if board_serial:
        node_params = [params_file, {'board_serial': board_serial}]
    else:
        node_params = [params_file]

    def want(name):
        # enabled:=all 时全开；否则用逗号分隔的白名单
        return IfCondition(PythonExpression([
            "'", enabled, "'.strip() == 'all' or '",
            name, "' in [x.strip() for x in '", enabled, "'.split(',')]",
        ]))

    declare_args = [
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='参数文件路径'),
        DeclareLaunchArgument('log_level', default_value='info',
                              description='日志级别'),
        DeclareLaunchArgument('enabled', default_value='all',
                              description='要启动的节点，逗号分隔；all 表示全部'),
    ]

    nodes = [
        ('bridge',  'sentry_bridge',     'sentry_bridge_node'),
        ('imu',     'sentry_control',    'imu_ekf_node'),
        ('chassis', 'sentry_control',    'chassis_controller_node'),
        ('gimbal',  'sentry_control',    'gimbal_controller_node'),
        ('shoot',   'sentry_control',    'shoot_controller_node'),
        ('referee', 'sentry_referee',    'referee_node'),
        ('ui',      'sentry_referee',    'sentry_ui_node'),
    ]

    actions = [LogInfo(msg='=== PolarBear Sentry RMCS 上位机启动 ===')]
    for name, pkg, exe in nodes:
        actions.append(Node(
            package=pkg,
            executable=exe,
            name=exe.replace('_node', ''),
            output='screen',
            emulate_tty=True,
            parameters=node_params,
            arguments=['--ros-args', '--log-level', log_level],
            condition=want(name),
            # ⚠️ 必须 respawn。
            #    librmcs 在 USB 断连时**硬编码了两处 std::terminate()**
            #    （host/src/transport/usb/usb.cpp 与 protocol/handler.cpp），
            #    所以拔 USB / C 板掉电 / 板子 IWDG 复位都会让 sentry_bridge 直接 abort。
            #    而且它是容器 PID 1（ros2 launch）的子进程：
            #    子进程 abort 不会让容器退出。compose 的 restart 策略（默认 no，
            #    见 docker/docker-compose.yml 的 SENTRY_RESTART_POLICY）也救不回来，
            #    结果是"容器 Up、bridge 已死"——最危险的组合（看起来一切正常，实际车不动）。
            #    respawn 让 launch 在 1 秒后把它拉起来。
            #
            #    控制节点也一起 respawn：bridge 重连后控制器若带着陈旧的 PID 积分
            #    和模式状态直接出力会很危险，让它们一起重启更安全。
            respawn=True,
            respawn_delay=1.0,
        ))

    return LaunchDescription(declare_args + actions)