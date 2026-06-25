#!/usr/bin/env python3
# -- coding: utf-8 -- #

## @file dump_release_controller.py
#  @brief IC120 ダンプ排土を制御する ROS 2 ノード
#  @details `/start_release` (Bool) を受信すると，ダンプ関節を上げ位置 (1.0 rad) まで
#           駆動し，目標位置到達後に `wait_seconds` 秒間待機してから初期位置 (0.0 rad) へ戻す一連の動作を実行する．
#           完了時に `/end_release` (Bool) をパブリッシュする．
#
#  @par Subsctibe Topics
#   - `/start_release` (std_msgs/Bool) : 排土動作開始トリガー
#   - `/{robot_namespace}/joint_states` (sensor_msgs/JointState) : ダンプ関節の現在角度
#
#  @par Publish Topics
#   - `/{robot_namespace}/rot_dump_cmd` (com3_msgs/JointCmd) : ダンプ関節への角度指令
#   - `/end_release` (std_msgs/Bool) : 排土動作完了通知
#
#  @par Parameters
#   - `robot_namespace` (string, default: "ic120_0") : ロボット名前空間（トピック名に使用）
#   - `dump_joint_name` (string, default: "dump_joint") : 制御対象の関節名
#   - `wait_seconds` (double, default: 3.0) : 上げ位置での待機時間 [s]
#   - `tolerance` (double, default: 0.02) : 目標位置到達判定の許容誤差 [rad]


import rclpy
from rclpy.node import Node

from std_msgs.msg import Bool
from sensor_msgs.msg import JointState
from com3_msgs.msg import JointCmd


class ReleaseController(Node):
    def __init__(self):
        super().__init__('dump_release_controller')

        # Parameters
        self.declare_parameter('robot_namespace', 'ic120_0')
        self.declare_parameter('dump_joint_name', 'dump_joint')
        self.declare_parameter('wait_seconds', 3.0)
        self.declare_parameter('tolerance', 0.02)

        self.robot_namespace = self.get_parameter('robot_namespace').value
        self.dump_joint_name = self.get_parameter('dump_joint_name').value
        self.wait_seconds = float(self.get_parameter('wait_seconds').value)
        self.tolerance = float(self.get_parameter('tolerance').value)

        # State
        self.state = 'IDLE'   # IDLE / RAISING / WAITING / LOWERING
        self.current_dump_pos = None
        self.wait_timer = None

        # Subscribers
        self.start_sub = self.create_subscription(
            Bool,
            '/start_release',
            self.start_release_callback,
            10
        )

        self.joint_state_sub = self.create_subscription(
            JointState,
            f'/{self.robot_namespace}/joint_states',
            self.joint_state_callback,
            10
        )

        # Publishers
        self.end_pub = self.create_publisher(
            Bool,
            '/end_release',
            10
        )

        self.dump_cmd_pub = self.create_publisher(
            JointCmd,
            f'/{self.robot_namespace}/rot_dump_cmd',
            10
        )

        self.get_logger().info('release_controller started')

    def start_release_callback(self, msg: Bool):
        if not msg.data:
            return

        if self.state != 'IDLE':
            self.get_logger().warn(f'Ignoring /start_release because state = {self.state}')
            return

        self.get_logger().info('Received /start_release = True, start raising vessel')
        self.publish_dump_cmd(target_position=1.0)
        self.state = 'RAISING'

    def joint_state_callback(self, msg: JointState):
        if self.dump_joint_name not in msg.name:
            return

        idx = msg.name.index(self.dump_joint_name)
        if idx >= len(msg.position):
            return

        self.current_dump_pos = msg.position[idx]

        # 上げ動作中：1.0 ± tol に入ったら n 秒待機
        if self.state == 'RAISING':
            if self.is_close(self.current_dump_pos, 1.0, self.tolerance):
                self.get_logger().info(
                    f'{self.dump_joint_name} reached raised position: {self.current_dump_pos:.3f}. '
                    f'Wait {self.wait_seconds} seconds.'
                )
                self.state = 'WAITING'
                self.start_wait_timer()

        # 下げ動作中：0.0 ± tol に入ったら完了
        elif self.state == 'LOWERING':
            if self.is_close(self.current_dump_pos, 0.0, self.tolerance):
                self.get_logger().info(
                    f'{self.dump_joint_name} returned to initial position: {self.current_dump_pos:.3f}. '
                    'Publish /end_release = True'
                )
                end_msg = Bool()
                end_msg.data = True
                self.end_pub.publish(end_msg)
                self.state = 'IDLE'

    def start_wait_timer(self):
        if self.wait_timer is not None:
            self.wait_timer.cancel()
            self.wait_timer = None

        self.wait_timer = self.create_timer(self.wait_seconds, self.wait_timer_callback)

    def wait_timer_callback(self):
        if self.wait_timer is not None:
            self.wait_timer.cancel()
            self.wait_timer = None

        if self.state != 'WAITING':
            return

        self.get_logger().info('Wait finished, start lowering vessel')
        self.publish_dump_cmd(target_position=0.0)
        self.state = 'LOWERING'

    def publish_dump_cmd(self, target_position: float):
        msg = JointCmd()
        msg.joint_name = [self.dump_joint_name]
        msg.position = [float(target_position)]
        #msg.velocity = [0.0]
        #msg.effort = [0.0]
        self.dump_cmd_pub.publish(msg)

        self.get_logger().info(
            f'Publish /ic120/rot_dump_cmd: '
            f'joint_name=[{self.dump_joint_name}], position=[{target_position}], velocity=[0.0], effort=[0.0]'
        )

    @staticmethod
    def is_close(value: float, target: float, tol: float) -> bool:
        return abs(value - target) <= tol


def main(args=None):
    rclpy.init(args=args)
    node = ReleaseController()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
