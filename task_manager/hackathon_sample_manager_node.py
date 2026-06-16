'''
Create Date : 2026/06/12
Author : Ryoya SATO
License : Apach-2.0
'''

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSDurabilityPolicy, ReliabilityPolicy
from enum import Enum

# ======================================
# [状態定義] Task State
# 現在, zx200(ドラグショベル)やic120(クローラダンプ)が「作業のどの段階にいるのか」を管理するためのラベル
# ======================================

class TaskState( Enum):
    INIT = 0                        # 最初の待機状態
    WAITING_ZX200_DIG = 1          # zx200(ドラグショベル)が掘削を終えるのを待っている状態
    WAITING_IC120_TRANSPORT = 2    # ic120(クローラダンプ)が排土場所に到着するのを待っている状態
    WAITING_IC120_DUMP = 3         # ic120が荷台(ベゼル)を上げ終わるのを待っている状態
    WAITING_IC120_TILT_DOWN = 4    # ic120が荷台を下げ終わるのを待っている状態
    WAITING_IC120_RETURN = 5       # ic120が元の位置に帰ってくるのを待っている状態
    COMPLETE = 6                    # 全ての作業が完了

class TaskManagerNode(Node):
    def __init__(self):
        super().__init__('hackathon_sample_manager_node', parameter_overrides=[Parameter('use_sim_time',Parameter.Type.BOOL, True)])

        # ====================================================================
        # 1. 通信設定(QoS)
        # DURABILITY = TRANSIENT_LOCAL を設定することで, 「指示を送った瞬間に
        # 相手が起動してなくても, 相手が起動した瞬間に必ず指示が届く」
        # 堅実な通信設定にしている
        # =====================================================================

        tm_qos  = QoSProfile(
                reliability = ReliabilityPolicy.RELIABLE,
                history = QoSHistoryPolicy.KEEP_LAST,
                depth = 1,
                durability = QoSDurabilityPolicy.TRANSIENT_LOCAL
                )

        # --- [1] zx200(ドラグショベル)との通信網 ---
        self.pub_start_dig = self.create_publisher( Bool, '/start_dig', 10)
        self.sub_end_dig = self.create_subscription( Bool, '/end_dig', self.cb_end_dig, 10)

        # --- [2] ic120(クローラダンプ)との通信網 ---
        # [送信]ic120への指示出し
        self.pub_ic120_transport = self.create_publisher( Bool, '/ic120/start_transport', tm_qos)
        self.pub_ic120_tilt_up = self.create_publisher( Bool, '/ic120/tilt_up_cmd', tm_qos)
        self.pub_ic120_tilt_down = self.create_publisher( Bool, '/ic120/tilt_down_cmd', tm_qos)
        self.pub_ic120_return = self.create_publisher( Bool, '/ic120/start_return', tm_qos)

        # [受信]ic120からの報告待ち
        self.sub_ic120_arrived_dump = self.create_subscription( Bool, '/ic120/arrived_dump', self.cb_arrived_dump, tm_qos) 
        self.sub_ic120_dump_done = self.create_subscription( Bool, '/ic120/dump_completed', self.cb_dump_done, tm_qos)
        self.sub_ic120_tilt_down_done = self.create_subscription( Bool, '/ic120/tilt_down_completed', self.cb_tilt_down_done, tm_qos)
        self.sub_ic120_arrived_home = self.create_subscription( Bool, '/ic120/arrived_home',self.cb_arrived_home, tm_qos)

        # 起動直後の状態はINIT(待機中)にセット
        self.current_state = TaskState.INIT

        self.get_logger().info("--- TASK MANAGER READY ---")
        
        # 他のnodeが完全に起動するまで待機
        # ROS2のシステムは起動後, 通信が繋がるまでコンマ数秒のラグが生じる為
        self.timer_start = self.create_timer( 1.0, self.start_sequence)

    # ====================================================
    # ---[作業手順の進行ロジック] ---
    # 各重機から「終わったよ!」という報告を受け取るたびに, 次の指示を出します
    # ====================================================

    def start_sequence(self):
        # 最初の指示：zx200に掘削開始を命じる
        if self.current_state == TaskState.INIT:
            if self.pub_start_dig.get_subscription_count() > 0:
                self.get_logger().info(">>> Step 1 : Send to zx200 for digging start")
                msg = Bool()
                msg.data = True
                self.pub_start_dig.publish( msg)
            
                self.current_state = TaskState.WAITING_ZX200_DIG
                self.timer_start.cancel()
            else:
                self.get_logger().warn("ZX200の通信接続を待機中...")

    # --- 各重機からの報告を受取次の作業に進むコールバック ---

    def cb_end_dig(self, msg):
        # zx200「掘削完了」-> ダンプ「運搬開始」
        if msg.data and self.current_state == TaskState.WAITING_ZX200_DIG:
            self.get_logger().info("<<< Step 2 : Received end of Digging from zx200")
            self.get_logger().info(">>> Step 3 : Send to ic120 for transpotation")

            self.current_state = TaskState.WAITING_IC120_TRANSPORT
            
            msg_out = Bool()
            msg_out.data = True
            self.pub_ic120_transport.publish( msg_out)

    def cb_arrived_dump(self, msg):
        # ダンプ「到着」-> ダンプ「荷台上げ」
        if msg.data and self.current_state == TaskState.WAITING_IC120_TRANSPORT:
            self.get_logger().info("<<< Step 4 :Received a Notification from ic120")
            self.get_logger().info(">>> Step 4 : Send to ic120 for tilt bezel(up)")

            self.current_state = TaskState.WAITING_IC120_DUMP
            msg_out = Bool()
            msg_out.data = True
            self.pub_ic120_tilt_up.publish(msg_out)

    def cb_dump_done(self, msg):
        # ダンプ「排土完了」-> ダンプ「荷台下げ」
        if msg.data and self.current_state == TaskState.WAITING_IC120_DUMP:
            self.get_logger().info("<<< Step 5 :Received a Notification from ic120")
            self.get_logger().info(">>> Step 5 : Send to ic120 for tilt bezel(down)")

            self.current_state = TaskState.WAITING_IC120_TILT_DOWN
            msg_out = Bool()
            msg_out.data = True
            self.pub_ic120_tilt_down.publish( msg_out)
            
    def cb_tilt_down_done(self, msg):
        # ダンプ「荷台下げ完了」-> ダンプ「所定の位置に戻れ」
        if msg.data and self.current_state == TaskState.WAITING_IC120_TILT_DOWN:
            self.get_logger().info("<<< Step 6 :Received a signal from ic120")
            self.get_logger().info(">>> Step 6 :Send to ic120 for return home position ")

            self.current_state = TaskState.WAITING_IC120_RETURN

            msg_out = Bool()
            msg_out.data = True
            self.pub_ic120_return.publish( msg_out)

    def cb_arrived_home(self, msg):
        # ダンプ「到着」-> 全工程完了
        if msg.data and self.current_state == TaskState.WAITING_IC120_RETURN:
            self.get_logger().info("<<< Step 7 :Received a Return signal form ic120")
            self.get_logger().info("--- All Task Complete. Finished Systems ---")

            self.current_state = TaskState.COMPLETE

            # 必要に応じて, ここからTaskState.INITに戻しループさせることも可能

def main(args=None):
    rclpy.init(args=args)
    node = TaskManagerNode()
    try:
        rclpy.spin(node)        # ノードを動かし続ける
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
