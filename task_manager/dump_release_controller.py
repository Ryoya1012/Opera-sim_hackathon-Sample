#!/usr/bin/env python3
# -- coding: utf-8 -- #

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
        # 1回のステップ(0.05秒)で動かす角度（スムーズな動作のため追加）
        self.declare_parameter('step_size', 0.02) 

        self.robot_namespace = self.get_parameter('robot_namespace').value
        self.dump_joint_name = self.get_parameter('dump_joint_name').value
        self.wait_seconds = float(self.get_parameter('wait_seconds').value)
        self.tolerance = float(self.get_parameter('tolerance').value)
        self.step_size = float(self.get_parameter('step_size').value)

        # State
        self.state = 'IDLE'   # IDLE / RAISING / WAITING / LOWERING
        self.current_dump_pos = 0.0
        self.target_dump_pos = 0.0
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

        # 常に小刻みに角度を送信し続けるためのメインループタイマー
        self.control_timer = self.create_timer(0.05, self.control_timer_callback)

        self.get_logger().info('release_controller started (Smooth version)')

    def start_release_callback(self, msg: Bool):
        if not msg.data:
            return

        if self.state != 'IDLE':
            self.get_logger().warn(f'Ignoring /start_release because state = {self.state}')
            return

        self.get_logger().info('Received /start_release = True, start raising vessel')
        self.target_dump_pos = 1.0  # 目標を1.0(全開)に設定
        self.state = 'RAISING'

    def joint_state_callback(self, msg: JointState):
        if self.dump_joint_name not in msg.name:
            return

        idx = msg.name.index(self.dump_joint_name)
        if idx >= len(msg.position):
            return

        # 実際の角度をここでチェックして、到達判定を行う
        actual_pos = msg.position[idx]

        # 上げ動作中：1.0 ± tol に入ったら n 秒待機
        if self.state == 'RAISING':
            if self.is_close(actual_pos, 1.0, self.tolerance):
                self.get_logger().info(
                    f'{self.dump_joint_name} reached raised position: {actual_pos:.3f}. '
                    f'Wait {self.wait_seconds} seconds.'
                )
                self.state = 'WAITING'
                self.start_wait_timer()

        # 下げ動作中：0.0 ± tol に入ったら完了
        elif self.state == 'LOWERING':
            if self.is_close(actual_pos, 0.0, self.tolerance):
                self.get_logger().info(
                    f'{self.dump_joint_name} returned to initial position: {actual_pos:.3f}. '
                    'Publish /end_release = True'
                )
                end_msg = Bool()
                end_msg.data = True
                self.end_pub.publish(end_msg)
                self.state = 'IDLE'

    def control_timer_callback(self):
        # IDLEかWAITINGの時は何もしない
        if self.state in ['IDLE', 'WAITING']:
            return

        # 目標(target)に向けて、現在値(current)を少しずつ(step_size)近づける
        if self.current_dump_pos < self.target_dump_pos:
            self.current_dump_pos += self.step_size
            if self.current_dump_pos > self.target_dump_pos:
                self.current_dump_pos = self.target_dump_pos
        elif self.current_dump_pos > self.target_dump_pos:
            self.current_dump_pos -= self.step_size
            if self.current_dump_pos < self.target_dump_pos:
                self.current_dump_pos = self.target_dump_pos

        # 計算した少しずつの角度を送信
        self.publish_dump_cmd(self.current_dump_pos)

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
        self.target_dump_pos = 0.0 # 目標を0.0(初期位置)に設定
        self.state = 'LOWERING'

    def publish_dump_cmd(self, position: float):
        msg = JointCmd()
        msg.joint_name = [self.dump_joint_name]
        msg.position = [float(position)]
        self.dump_cmd_pub.publish(msg)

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
