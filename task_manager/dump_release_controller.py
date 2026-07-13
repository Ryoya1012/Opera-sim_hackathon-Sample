#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
Create Date : 2026/07/13
Author      : Ryoya SATO
License     : Apache-2.0

IC120 dump vessel controller

Subscribe:
    /ic120/tilt_up_cmd
        task_managerからの荷台上昇指令

    /ic120/tilt_down_cmd
        task_managerからの荷台下降指令

    /ic120_0/joint_states
        Unityから送信される関節状態

Publish:
    /ic120_0/rot_dump_cmd
        Unityへの荷台関節位置指令

    /ic120/dump_completed
        荷台上昇および排土待機完了通知

    /ic120/tilt_down_completed
        荷台下降完了通知

Operation:
    /ic120/tilt_up_cmd = True
        ↓
    車両安定待機
        ↓
    荷台上昇
        ↓
    上昇位置で待機
        ↓
    /ic120/dump_completed = True
        ↓
    task_managerからの下降指令を待機
        ↓
    /ic120/tilt_down_cmd = True
        ↓
    荷台下降
        ↓
    /ic120/tilt_down_completed = True

QoS:
    指令購読:
        VOLATILE

        task_managerのTRANSIENT_LOCAL Publisherに保持された
        過去のTrueを、ノード起動直後に受信しないため。

    完了通知:
        TRANSIENT_LOCAL

        task_manager側のSubscriber設定と一致させるため。
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    QoSHistoryPolicy,
    QoSDurabilityPolicy,
    ReliabilityPolicy,
)

from std_msgs.msg import Bool
from sensor_msgs.msg import JointState
from com3_msgs.msg import JointCmd


class ReleaseController(Node):
    """IC120の荷台上昇および下降を制御するノード。"""

    STATE_IDLE = 'IDLE'
    STATE_PRE_WAIT = 'PRE_WAIT'
    STATE_RAISING = 'RAISING'
    STATE_RAISED_WAIT = 'RAISED_WAIT'
    STATE_WAITING_DOWN_COMMAND = 'WAITING_DOWN_COMMAND'
    STATE_LOWERING = 'LOWERING'

    def __init__(self):
        super().__init__('dump_release_controller')

        # ============================================================
        # Parameters
        # ============================================================

        self.declare_parameter(
            'robot_namespace',
            'ic120_0'
        )

        self.declare_parameter(
            'task_namespace',
            'ic120'
        )

        self.declare_parameter(
            'dump_joint_name',
            'dump_joint'
        )

        # 車両停止後、荷台を上げ始めるまでの待機時間
        self.declare_parameter(
            'pre_wait_seconds',
            2.0
        )

        # 荷台を上げた状態で保持する時間
        self.declare_parameter(
            'wait_seconds',
            5.0
        )

        # 荷台の全上げ位置
        self.declare_parameter(
            'raised_position',
            1.0
        )

        # 荷台の全下げ位置
        self.declare_parameter(
            'lowered_position',
            0.0
        )

        # 実関節位置の目標到達判定許容値
        self.declare_parameter(
            'tolerance',
            0.1
        )

        # 1制御周期当たりの指令値変化量
        self.declare_parameter(
            'step_size',
            0.02
        )

        # 制御周期
        self.declare_parameter(
            'control_period',
            0.1
        )

        self.robot_namespace = str(
            self.get_parameter(
                'robot_namespace'
            ).value
        ).strip('/')

        self.task_namespace = str(
            self.get_parameter(
                'task_namespace'
            ).value
        ).strip('/')

        self.dump_joint_name = str(
            self.get_parameter(
                'dump_joint_name'
            ).value
        )

        self.pre_wait_seconds = float(
            self.get_parameter(
                'pre_wait_seconds'
            ).value
        )

        self.wait_seconds = float(
            self.get_parameter(
                'wait_seconds'
            ).value
        )

        self.raised_position = float(
            self.get_parameter(
                'raised_position'
            ).value
        )

        self.lowered_position = float(
            self.get_parameter(
                'lowered_position'
            ).value
        )

        self.tolerance = float(
            self.get_parameter(
                'tolerance'
            ).value
        )

        self.step_size = float(
            self.get_parameter(
                'step_size'
            ).value
        )

        self.control_period = float(
            self.get_parameter(
                'control_period'
            ).value
        )

        self.validate_parameters()

        # ============================================================
        # Topic names
        # ============================================================

        self.tilt_up_topic = (
            f'/{self.task_namespace}/tilt_up_cmd'
        )

        self.tilt_down_topic = (
            f'/{self.task_namespace}/tilt_down_cmd'
        )

        self.dump_completed_topic = (
            f'/{self.task_namespace}/dump_completed'
        )

        self.tilt_down_completed_topic = (
            f'/{self.task_namespace}/tilt_down_completed'
        )

        self.joint_states_topic = (
            f'/{self.robot_namespace}/joint_states'
        )

        self.dump_cmd_topic = (
            f'/{self.robot_namespace}/rot_dump_cmd'
        )

        # ============================================================
        # QoS
        # ============================================================

        # task_managerからの指令受信用QoS
        #
        # VOLATILEにすることで、task_manager側の
        # TRANSIENT_LOCAL Publisherに保存されている過去のTrueを、
        # dump_release_controller起動直後に再受信しないようにする。
        #
        # 起動後に新しく送信された指令は受信できる。
        self.command_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.VOLATILE
        )

        # task_managerへの完了通知用QoS
        #
        # task_manager側のSubscriberがTRANSIENT_LOCALなので、
        # Publisher側もTRANSIENT_LOCALとする。
        self.completion_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        )

        # Unityとの指令・状態通信用QoS
        self.unity_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            durability=QoSDurabilityPolicy.VOLATILE
        )

        # ============================================================
        # State
        # ============================================================

        self.state = self.STATE_IDLE

        # Unityへ送信する現在の位置指令
        self.current_dump_pos = self.lowered_position

        # 現在の最終目標位置
        self.target_dump_pos = self.lowered_position

        # Unityから取得した実際の関節位置
        self.actual_dump_pos = self.lowered_position

        # dump_jointのJointStateを一度でも受信したか
        self.has_received_joint_state = False

        # タイマー
        self.pre_wait_timer = None
        self.raised_wait_timer = None

        # 完了通知の二重送信防止
        self.dump_completed_sent = False
        self.tilt_down_completed_sent = False

        # 制御ログを間引くためのカウンタ
        self.control_log_counter = 0

        # ============================================================
        # Subscribers
        # ============================================================

        # task_managerからの荷台上昇指令
        self.tilt_up_sub = self.create_subscription(
            Bool,
            self.tilt_up_topic,
            self.tilt_up_callback,
            self.command_qos
        )

        # task_managerからの荷台下降指令
        self.tilt_down_sub = self.create_subscription(
            Bool,
            self.tilt_down_topic,
            self.tilt_down_callback,
            self.command_qos
        )

        # Unityからの関節状態
        self.joint_state_sub = self.create_subscription(
            JointState,
            self.joint_states_topic,
            self.joint_state_callback,
            self.unity_qos
        )

        # ============================================================
        # Publishers
        # ============================================================

        # Unityへの荷台位置指令
        self.dump_cmd_pub = self.create_publisher(
            JointCmd,
            self.dump_cmd_topic,
            self.unity_qos
        )

        # 荷台上昇および待機完了通知
        self.dump_completed_pub = self.create_publisher(
            Bool,
            self.dump_completed_topic,
            self.completion_qos
        )

        # 荷台下降完了通知
        self.tilt_down_completed_pub = self.create_publisher(
            Bool,
            self.tilt_down_completed_topic,
            self.completion_qos
        )

        # ============================================================
        # Main control timer
        # ============================================================

        self.control_timer = self.create_timer(
            self.control_period,
            self.control_timer_callback
        )

        # ============================================================
        # Startup log
        # ============================================================

        self.get_logger().info(
            'dump_release_controller started.'
        )

        self.get_logger().info(
            f'Subscribe tilt-up command: '
            f'{self.tilt_up_topic}'
        )

        self.get_logger().info(
            f'Subscribe tilt-down command: '
            f'{self.tilt_down_topic}'
        )

        self.get_logger().info(
            f'Subscribe joint states: '
            f'{self.joint_states_topic}'
        )

        self.get_logger().info(
            f'Publish joint command: '
            f'{self.dump_cmd_topic}'
        )

        self.get_logger().info(
            f'Publish dump completion: '
            f'{self.dump_completed_topic}'
        )

        self.get_logger().info(
            f'Publish tilt-down completion: '
            f'{self.tilt_down_completed_topic}'
        )

        self.get_logger().info(
            'Command QoS durability: VOLATILE'
        )

        self.get_logger().info(
            'Completion QoS durability: TRANSIENT_LOCAL'
        )

        self.get_logger().info(
            f'Control parameters: '
            f'step_size={self.step_size:.3f}, '
            f'control_period={self.control_period:.3f}s, '
            f'raised_position={self.raised_position:.3f}, '
            f'lowered_position={self.lowered_position:.3f}'
        )

        self.get_logger().info(
            f'Initial state: {self.state}'
        )

    # ================================================================
    # Parameter validation
    # ================================================================

    def validate_parameters(self):
        """パラメータ値の妥当性を確認する。"""

        if not self.robot_namespace:
            raise ValueError(
                'robot_namespace must not be empty.'
            )

        if not self.task_namespace:
            raise ValueError(
                'task_namespace must not be empty.'
            )

        if not self.dump_joint_name:
            raise ValueError(
                'dump_joint_name must not be empty.'
            )

        if self.pre_wait_seconds < 0.0:
            raise ValueError(
                'pre_wait_seconds must be zero or greater.'
            )

        if self.wait_seconds < 0.0:
            raise ValueError(
                'wait_seconds must be zero or greater.'
            )

        if self.tolerance < 0.0:
            raise ValueError(
                'tolerance must be zero or greater.'
            )

        if self.step_size <= 0.0:
            raise ValueError(
                'step_size must be greater than zero.'
            )

        if self.control_period <= 0.0:
            raise ValueError(
                'control_period must be greater than zero.'
            )

        if self.raised_position <= self.lowered_position:
            raise ValueError(
                'raised_position must be greater than '
                'lowered_position.'
            )

    # ================================================================
    # Tilt-up command
    # ================================================================

    def tilt_up_callback(self, msg: Bool):
        """task_managerから荷台上昇指令を受信する。"""

        if not msg.data:
            return

        self.get_logger().info(
            f'Received {self.tilt_up_topic} = True. '
            f'Current state: {self.state}'
        )

        if self.state != self.STATE_IDLE:
            self.get_logger().warn(
                'Ignored tilt-up command because '
                f'current state is {self.state}.'
            )
            return

        self.cancel_pre_wait_timer()
        self.cancel_raised_wait_timer()

        self.dump_completed_sent = False
        self.tilt_down_completed_sent = False
        self.control_log_counter = 0

        # 現在の実位置を上昇開始位置として使用する。
        if self.has_received_joint_state:
            self.current_dump_pos = self.clamp_position(
                self.actual_dump_pos
            )
        else:
            self.get_logger().warn(
                'No dump_joint state has been received yet. '
                'Starting from lowered_position.'
            )

            self.current_dump_pos = self.lowered_position

        self.target_dump_pos = self.current_dump_pos

        self.get_logger().info(
            f'Current dump position: '
            f'{self.current_dump_pos:.3f}'
        )

        self.start_pre_wait()

    # ================================================================
    # Pre-wait
    # ================================================================

    def start_pre_wait(self):
        """荷台上昇前の車両安定待機を開始する。"""

        self.cancel_pre_wait_timer()

        self.state = self.STATE_PRE_WAIT

        self.get_logger().info(
            f'Waiting {self.pre_wait_seconds:.1f} seconds '
            'for vehicle stabilization.'
        )

        if self.pre_wait_seconds == 0.0:
            self.pre_wait_timer_callback()
            return

        self.pre_wait_timer = self.create_timer(
            self.pre_wait_seconds,
            self.pre_wait_timer_callback
        )

    def pre_wait_timer_callback(self):
        """安定待機終了後、荷台上昇を開始する。"""

        self.cancel_pre_wait_timer()

        if self.state != self.STATE_PRE_WAIT:
            return

        if self.has_received_joint_state:
            self.current_dump_pos = self.clamp_position(
                self.actual_dump_pos
            )
        else:
            self.current_dump_pos = self.lowered_position

        self.target_dump_pos = self.raised_position
        self.control_log_counter = 0
        self.state = self.STATE_RAISING

        self.get_logger().info(
            'Vehicle stabilization wait completed. '
            'Start raising dump vessel.'
        )

        self.get_logger().info(
            f'Raising command: '
            f'{self.current_dump_pos:.3f} '
            f'-> {self.target_dump_pos:.3f}'
        )

    # ================================================================
    # Tilt-down command
    # ================================================================

    def tilt_down_callback(self, msg: Bool):
        """task_managerから荷台下降指令を受信する。"""

        if not msg.data:
            return

        self.get_logger().info(
            f'Received {self.tilt_down_topic} = True. '
            f'Current state: {self.state}'
        )

        if self.state != self.STATE_WAITING_DOWN_COMMAND:
            self.get_logger().warn(
                'Ignored tilt-down command because '
                f'current state is {self.state}.'
            )
            return

        self.cancel_raised_wait_timer()

        if self.has_received_joint_state:
            self.current_dump_pos = self.clamp_position(
                self.actual_dump_pos
            )
        else:
            self.get_logger().warn(
                'No dump_joint state has been received. '
                'Starting lowering from raised_position.'
            )

            self.current_dump_pos = self.raised_position

        self.target_dump_pos = self.lowered_position
        self.control_log_counter = 0
        self.state = self.STATE_LOWERING

        self.get_logger().info(
            'Start lowering dump vessel.'
        )

        self.get_logger().info(
            f'Lowering command: '
            f'{self.current_dump_pos:.3f} '
            f'-> {self.target_dump_pos:.3f}'
        )

    # ================================================================
    # Joint state feedback
    # ================================================================

    def joint_state_callback(self, msg: JointState):
        """Unityから荷台関節の現在位置を取得する。"""

        if self.dump_joint_name not in msg.name:
            return

        index = msg.name.index(
            self.dump_joint_name
        )

        if index >= len(msg.position):
            self.get_logger().warn(
                f'JointState contains '
                f'{self.dump_joint_name}, '
                'but its position value is missing.'
            )
            return

        self.actual_dump_pos = float(
            msg.position[index]
        )

        self.has_received_joint_state = True

        if self.state == self.STATE_RAISING:
            self.check_raising_completed()

        elif self.state == self.STATE_LOWERING:
            self.check_lowering_completed()

    # ================================================================
    # Raising completion
    # ================================================================

    def check_raising_completed(self):
        """荷台が上昇位置へ到達したか確認する。"""

        if not self.is_close(
            self.actual_dump_pos,
            self.raised_position,
            self.tolerance
        ):
            return

        self.current_dump_pos = self.raised_position
        self.target_dump_pos = self.raised_position
        self.state = self.STATE_RAISED_WAIT

        # 最終目標位置を確実に送信する。
        self.publish_dump_cmd(
            self.raised_position
        )

        self.get_logger().info(
            f'{self.dump_joint_name} reached raised position. '
            f'actual={self.actual_dump_pos:.3f}, '
            f'target={self.raised_position:.3f}'
        )

        self.start_raised_wait()

    # ================================================================
    # Raised-position wait
    # ================================================================

    def start_raised_wait(self):
        """荷台上昇位置での排土待機を開始する。"""

        self.cancel_raised_wait_timer()

        self.get_logger().info(
            f'Hold raised position for '
            f'{self.wait_seconds:.1f} seconds.'
        )

        if self.wait_seconds == 0.0:
            self.raised_wait_timer_callback()
            return

        self.raised_wait_timer = self.create_timer(
            self.wait_seconds,
            self.raised_wait_timer_callback
        )

    def raised_wait_timer_callback(self):
        """上昇位置での待機完了を通知する。"""

        self.cancel_raised_wait_timer()

        if self.state != self.STATE_RAISED_WAIT:
            return

        self.state = self.STATE_WAITING_DOWN_COMMAND

        self.publish_dump_completed()

        self.get_logger().info(
            'Dump operation completed. '
            'Waiting for tilt-down command.'
        )

    # ================================================================
    # Lowering completion
    # ================================================================

    def check_lowering_completed(self):
        """荷台が初期位置へ戻ったか確認する。"""

        if not self.is_close(
            self.actual_dump_pos,
            self.lowered_position,
            self.tolerance
        ):
            return

        self.current_dump_pos = self.lowered_position
        self.target_dump_pos = self.lowered_position
        self.state = self.STATE_IDLE

        # 最終目標位置を確実に送信する。
        self.publish_dump_cmd(
            self.lowered_position
        )

        self.get_logger().info(
            f'{self.dump_joint_name} returned to lowered position. '
            f'actual={self.actual_dump_pos:.3f}, '
            f'target={self.lowered_position:.3f}'
        )

        self.publish_tilt_down_completed()

    # ================================================================
    # Main control loop
    # ================================================================

    def control_timer_callback(self):
        """
        RAISINGまたはLOWERING中に、目標位置までstep_sizeずつ
        JointCmdを変化させてUnityへ送信する。

        指令値が目標値へ到達した後も、実関節位置が到達するまでは
        最終目標値を継続して送信する。
        """

        if self.state not in [
            self.STATE_RAISING,
            self.STATE_LOWERING
        ]:
            return

        difference = (
            self.target_dump_pos
            - self.current_dump_pos
        )

        if abs(difference) <= self.step_size:
            self.current_dump_pos = self.target_dump_pos

        elif difference > 0.0:
            self.current_dump_pos += self.step_size

        else:
            self.current_dump_pos -= self.step_size

        self.current_dump_pos = self.clamp_position(
            self.current_dump_pos
        )

        self.publish_dump_cmd(
            self.current_dump_pos
        )

        # 約1秒に1回だけ制御状態を表示する。
        self.control_log_counter += 1

        log_interval = max(
            1,
            int(round(1.0 / self.control_period))
        )

        if self.control_log_counter >= log_interval:
            self.get_logger().info(
                f'Dump control: '
                f'state={self.state}, '
                f'command={self.current_dump_pos:.3f}, '
                f'actual={self.actual_dump_pos:.3f}, '
                f'target={self.target_dump_pos:.3f}, '
                f'feedback_received='
                f'{self.has_received_joint_state}'
            )

            self.control_log_counter = 0

    # ================================================================
    # Publishers
    # ================================================================

    def publish_dump_cmd(
        self,
        position: float
    ):
        """Unityへ荷台関節の位置指令を送信する。"""

        msg = JointCmd()

        msg.joint_name = [
            self.dump_joint_name
        ]

        # 0: position control
        msg.control_type = 0

        msg.position = [
            float(position)
        ]

        msg.velocity = []
        msg.effort = []

        self.dump_cmd_pub.publish(msg)

    def publish_dump_completed(self):
        """荷台上昇および排土待機完了を通知する。"""

        if self.dump_completed_sent:
            return

        msg = Bool()
        msg.data = True

        self.dump_completed_pub.publish(msg)
        self.dump_completed_sent = True

        self.get_logger().info(
            f'Published {self.dump_completed_topic} = True'
        )

    def publish_tilt_down_completed(self):
        """荷台下降完了を通知する。"""

        if self.tilt_down_completed_sent:
            return

        msg = Bool()
        msg.data = True

        self.tilt_down_completed_pub.publish(msg)
        self.tilt_down_completed_sent = True

        self.get_logger().info(
            f'Published '
            f'{self.tilt_down_completed_topic} = True'
        )

    # ================================================================
    # Timer management
    # ================================================================

    def cancel_pre_wait_timer(self):
        """荷台上昇前の待機タイマーを停止する。"""

        if self.pre_wait_timer is not None:
            self.pre_wait_timer.cancel()
            self.pre_wait_timer = None

    def cancel_raised_wait_timer(self):
        """上昇位置保持タイマーを停止する。"""

        if self.raised_wait_timer is not None:
            self.raised_wait_timer.cancel()
            self.raised_wait_timer = None

    # ================================================================
    # Utility
    # ================================================================

    def clamp_position(
        self,
        position: float
    ) -> float:
        """指令値を荷台の設定範囲内に制限する。"""

        return max(
            self.lowered_position,
            min(
                self.raised_position,
                float(position)
            )
        )

    @staticmethod
    def is_close(
        value: float,
        target: float,
        tolerance: float
    ) -> bool:
        """値が許容範囲内で目標値に到達したか確認する。"""

        return abs(value - target) <= tolerance

    # ================================================================
    # Shutdown
    # ================================================================

    def destroy_node(self):
        """終了時にタイマーを停止する。"""

        self.cancel_pre_wait_timer()
        self.cancel_raised_wait_timer()

        if self.control_timer is not None:
            self.control_timer.cancel()

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)

    node = ReleaseController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.get_logger().info(
            'Keyboard interrupt received. '
            'Shutting down.'
        )

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
