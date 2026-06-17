import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():

    # =========================================
    # [1] 共通の基盤環境の読み込み
    # 重機が動くために必要な「地図」や「自己位置推定(EKF)」などの
    # 基礎的な立ち上げファイル(Launchファイル)を指定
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
    # システム起動から30秒待ってから荷台を動かすコントローラを起動

    dump_controller = TimerAction(
                period = 30.0,
                actions = [
                        ExecuteProcess(
                            cmd = ['ros2','run','task_manager','dump_release_controller', '--ros-args','-p','use_sim_time:=true'],
                                output = 'screen',
                            )
                    ]
            )

    # [ドラグショベル(zx200)]
    # 作業の要となるステートマシン(掘削ロジック)を即座に起動

    zx200_arm_brain = TimerAction(
                period = 0.0,
                actions = [
                        Node(
                            package = 'zx200_autonomy',
                            executable = 'state_machine_node',
                            output = 'screen',
                            parameters=[{'use_sim_time':True}],
                            )
                    ]
            )

    # =======================================================
    # [クローラダンプ(ic120)]
    # 移動制御ノード
    # Nav2の目的地設定や, コマンドの橋渡し(remap)設定を行う
    # =======================================================

    ic120_brain = TimerAction(
                period = 5.0,
                actions = [
                        Node(
                            package = 'ic120_autonomy',
                            executable = 'ic120_autonomy_node',
                            output = 'screen',
                            parameters=[{'use_sim_time':True},
                                        {'action_server_name':'/ic120_0/navigate_to_pose'}
                                        ],
                            # ic120の制御信号を, シミュレーション側の標準トピックへ繋ぎ替える設定
                            remappings=[
                                ('/ic120_0/cmd_vel', '/cmd_vel'),
                                ('/ic120_0/track_cmd', '/ic120_0track_cmd')]
                            )
                    ]
            )

    # [全体司令塔(Task Manager)]
    # 全重機が揃った5秒後に起動し, 作業シーケンスを開始

    site_manager = TimerAction(
                period = 5.0,
                actions = [
                        Node(
                            package = 'task_manager',
                            executable = 'hackathon_sample_manager_node',
                            name = 'hackathon_sample_manager_node',
                            output = 'screen',
                            parameters=[{'use_sim_time':True}],
                            )
                    ]
            )

    # [中継ノード(Relay)]
    # 速度指令を別の名前のトピックへ自動転送する「郵便局」の役割

    relay_cmd_vel = Node(
            package='topic_tools',
            executable = 'relay',
            name = 'relay_cmd_vel',
            arguments = ['/ic120_0/cmd_vel', '/cmd_vel']
            )

    # ==========================================================
    # [3] 起動実行
    # 上記で定義した全てのノードをリスト化して, 一度に起動する
    # ==========================================================

    return LaunchDescription([
        ic120_navigation,
        dump_controller,
        zx200_arm_brain,
        ic120_brain,
        site_manager,
        relay_cmd_vel
        ])
