#!/usr/bin/env python3
# -*- coding: utf-8 -*-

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
        # 滑らかに動かすためのステップ幅
        self.declare_parameter('step_size', 0.005) 

        self.robot_namespace = self.get_parameter('robot_namespace').value
        self.dump_joint_name = self.get_parameter('dump_joint_name').value
        self.wait_seconds = float(self.get_parameter('wait_seconds').value)
        self.tolerance = float(self.get_parameter('tolerance').value)
        self.step_size = float(self.get_parameter('step_size').value)

        # State (PRE_WAIT を追加)
        self.state = 'IDLE'   # IDLE / PRE_WAIT / RAISING / WAITING / LOWERING
        self.current_dump_pos = 0.0
        self.target_dump_pos = 0.0
        
        self.pre_wait_timer = None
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

        # 常に小刻みに角度を送信し続けるためのメインループタイマー(20Hz)
        self.control_timer = self.create_timer(0.05, self.control_timer_callback)

        self.get_logger().info('release_controller started (Smooth & Stable version)')

    def start_release_callback(self, msg: Bool):
        if not msg.data:
            return

        if self.state != 'IDLE':
            return

        # ★ 修正ポイント: 到着後、すぐに上げずに「2秒待機」状態(PRE_WAIT)に入る
        self.get_logger().info('Received /start_release. Waiting 2.0s for the vehicle to stabilize...')
        self.state = 'PRE_WAIT'
        self.pre_wait_timer = self.create_timer(2.0, self.pre_wait_timer_callback)

    # ★ 修正ポイント: 2秒経ったら実際に目標値をセットしてRAISING状態にする
    def pre_wait_timer_callback(self):
        if self.pre_wait_timer is not None:
            self.pre_wait_timer.cancel()
            self.pre_wait_timer = None
            
        self.get_logger().info('Vehicle stabilized. Start raising vessel.')
        self.target_dump_pos = 1.0
        self.state = 'RAISING'

    def joint_state_callback(self, msg: JointState):
        if self.dump_joint_name not in msg.name:
            return

        idx = msg.name.index(self.dump_joint_name)
        if idx >= len(msg.position):
            return

        actual_pos = msg.position[idx]

        if self.state == 'RAISING':
            if self.is_close(actual_pos, 1.0, self.tolerance):
                self.get_logger().info(
                    f'{self.dump_joint_name} reached raised position. Wait {self.wait_seconds} seconds.'
                )
                self.state = 'WAITING'
                self.start_wait_timer()

        elif self.state == 'LOWERING':
            if self.is_close(actual_pos, 0.0, self.tolerance):
                self.get_logger().info(f'{self.dump_joint_name} returned to initial position.')
                end_msg = Bool()
                end_msg.data = True
                self.end_pub.publish(end_msg)
                self.state = 'IDLE'

    def control_timer_callback(self):
        # IDLE, PRE_WAIT, WAITING の時は何もしない
        if self.state in ['IDLE', 'PRE_WAIT', 'WAITING']:
            return

        if self.current_dump_pos < self.target_dump_pos:
            self.current_dump_pos += self.step_size
            if self.current_dump_pos > self.target_dump_pos:
                self.current_dump_pos = self.target_dump_pos
        elif self.current_dump_pos > self.target_dump_pos:
            self.current_dump_pos -= self.step_size
            if self.current_dump_pos < self.target_dump_pos:
                self.current_dump_pos = self.target_dump_pos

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
        self.target_dump_pos = 0.0 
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
