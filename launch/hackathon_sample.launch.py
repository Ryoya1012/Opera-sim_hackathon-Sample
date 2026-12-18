import errno
import os
import socket

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def reserve_sample_domain(context):
    # The sample uses absolute task and actuator topics shared by all its nodes.
    domain = int(context.environment.get('ROS_DOMAIN_ID', '0'))
    guard = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    try:
        guard.bind(f'\0opera.hackathon_sample.{domain}')
    except OSError as error:
        guard.close()
        if error.errno == errno.EADDRINUSE:
            raise RuntimeError(
                f'ROS_DOMAIN_ID={domain} では既にサンプルが起動しています。'
                '先に稼働中のサンプルを終了してください。') from error
        raise
    # Keep the socket for the launch lifetime. Linux releases it on process exit.
    context.extend_globals({'opera_sample_domain_guard': guard})


def generate_launch_description():

    # =========================================
    # [1] 共通の基盤環境の読み込み
    # =========================================

    ic120_standby_launch = os.path.join(
                get_package_share_directory('ic120_unity'),
                'launch',
                'ic120_standby_ekf.launch.py'
            )

    ic120_navigation = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(ic120_standby_launch)
            )

    # [ダンプ荷台制御]
    # Canvasで修正した最新のコントローラを起動
    dump_controller = TimerAction(
                period = 10.0, # 起動を早めて安定化させる
                actions = [
                        Node(
                            package = 'task_manager',
                            executable = 'dump_release_controller',
                            name = 'dump_release_controller',
                            output = 'screen',
                            parameters=[{'use_sim_time': True}]
                        )
                    ]
            )

    # [ドラグショベル(zx200)]
    zx200_arm_brain = TimerAction(
                period = 0.0,
                actions = [
                        Node(
                            package = 'zx200_autonomy',
                            executable = LaunchConfiguration('zx200_controller'),
                            output = 'screen',
                            parameters=[{'use_sim_time': True}],
                            )
                    ]
            )

    # [クローラダンプ(ic120)]
    ic120_brain = TimerAction(
                period = 5.0,
                actions = [
                        Node(
                            package = 'ic120_autonomy',
                            executable = 'ic120_autonomy_node',
                            output = 'screen',
                            parameters=[{'use_sim_time': True},
                                        {'action_server_name':'/ic120_0/navigate_to_pose'}
                                        ],
                            remappings=[
                                ('/ic120_0/cmd_vel', '/cmd_vel'),
                                ('/ic120_0/track_cmd', '/ic120_0track_cmd')]
                            )
                    ]
            )

    # [全体司令塔(Task Manager)]
    site_manager = TimerAction(
                period = 5.0,
                actions = [
                        Node(
                            package = 'task_manager',
                            executable = 'hackathon_sample_manager_node',
                            name = 'hackathon_sample_manager_node',
                            output = 'screen',
                            parameters=[{'use_sim_time': True}],
                            )
                    ]
            )

    # [重要] relay_cmd_vel ノードは自動運転と手動操作の干渉を招くため削除します。
    # 制御指令は各ノードから直接トピックへパブリッシュされるべきです。

    return LaunchDescription([
        DeclareLaunchArgument(
            "zx200_controller", default_value="state_machine_node",
            choices=["state_machine_node", "learned_cycle"]),
        OpaqueFunction(function=reserve_sample_domain),
        ic120_navigation,
        dump_controller,
        zx200_arm_brain,
        ic120_brain,
        site_manager
        ])
