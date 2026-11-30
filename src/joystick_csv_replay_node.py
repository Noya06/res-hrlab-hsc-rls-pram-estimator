#!/usr/bin/env python3
import csv
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Float64, Float64MultiArray, Bool

# デフォルトで使用するCSVファイル（コード中で明示的に指定）
DEFAULT_CSV_PATH = '/home/hurolab/Programs/hsc_rls_pram_ws/data/hum_result_20261120_210608_steps10000.csv'


class JoystickCsvReplayNode(Node):
    """
    記録済みCSVデータをもとにジョイスティックを駆動（FFB経由）および／または
    ジョイスティック状態を配信し、機体の走行とRLSオンラインチューニングを実行するノード。
    """

    def __init__(self):
        super().__init__('joystick_csv_replay_node')

        # パラメータ宣言
        self.declare_parameter('csv_path', DEFAULT_CSV_PATH)
        self.declare_parameter('publish_rate_hz', 100.0)
        self.declare_parameter('target_roll_source', 'phi_hum')  # 'phi_hum' または 'target_roll'
        self.declare_parameter('publish_target_roll', True)
        self.declare_parameter('publish_joystick_state', False)
        self.declare_parameter('publish_update_enabled', True)
        self.declare_parameter('start_delay_sec', 1.0)
        self.declare_parameter('loop', False)
        # moza_joystick_bridge_nodeがY軸を反転しているため、phi_humをFFBへ送る際は
        # 符号を反転しないと再現方向が逆になる。通常モード(IOC+RLS出力を送る場合)は
        # すでにシステム全体で符号が整合しているので反転不要（デフォルトFalse）。
        # CSV再現モードでphi_humをそのままFFBに渡す場合はTrueにすること。
        self.declare_parameter('invert_target_roll_for_ffb', False)

        self.csv_path_str = self.get_parameter('csv_path').value
        self.publish_rate_hz = self.get_parameter('publish_rate_hz').value
        self.target_roll_source = self.get_parameter('target_roll_source').value
        self.publish_target_roll = self.get_parameter('publish_target_roll').value
        self.publish_joystick_state = self.get_parameter('publish_joystick_state').value
        self.publish_update_enabled = self.get_parameter('publish_update_enabled').value
        self.start_delay_sec = self.get_parameter('start_delay_sec').value
        self.loop = self.get_parameter('loop').value
        self.invert_target_roll_for_ffb = self.get_parameter('invert_target_roll_for_ffb').value

        # パブリッシャーの設定
        self.target_roll_pub = self.create_publisher(Float64, '/joystick/target_roll', 10)
        self.joystick_state_pub = self.create_publisher(Float64MultiArray, '/joystick/joystick_state', 10)

        transient_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.update_enabled_pub = self.create_publisher(Bool, '/rls/update_enabled', transient_qos)

        # CSVデータの読み込み
        self.data_rows = []
        self.load_csv()

        self.current_index = 0
        self.start_time = self.get_clock().now()
        self.update_enabled_sent = False

        timer_period = 1.0 / self.publish_rate_hz
        self.timer = self.create_timer(timer_period, self.timer_callback)

        self.get_logger().info(
            f"JoystickCsvReplayNode started. CSV: {self.csv_path_str}, "
            f"Rate: {self.publish_rate_hz}Hz, Rows: {len(self.data_rows)}, "
            f"TargetSource: {self.target_roll_source}, "
            f"PublishTargetRoll: {self.publish_target_roll}, "
            f"PublishJoystickState: {self.publish_joystick_state}, "
            f"InvertTargetRollForFFB: {self.invert_target_roll_for_ffb}"
        )

    def load_csv(self):
        target_path = Path(self.csv_path_str)
        if not target_path.exists():
            # 相対パスや別ディレクトリのフォールバック
            alt_path = Path(__file__).resolve().parents[4] / 'data' / 'hum_result_20261120_210608_steps10000.csv'
            if alt_path.exists():
                target_path = alt_path
            else:
                self.get_logger().error(f"指定されたCSVファイルが見つかりません: {self.csv_path_str}")
                return

        self.get_logger().info(f"CSVファイルを読み込み中: {target_path}")
        with open(target_path, 'r', encoding='utf-8') as f:
            lines = [line.strip() for line in f if line.strip() and not line.strip().startswith('#')]

        if not lines:
            self.get_logger().error("CSVファイルが空か、有効なデータ行がありません")
            return

        reader = csv.reader(lines)
        header = next(reader)
        col_map = {name.strip(): idx for idx, name in enumerate(header)}

        # 必要な列の確認
        phi_hum_idx = col_map.get('phi_hum', col_map.get('phi_hum_y', -1))
        target_roll_idx = col_map.get('target_roll', col_map.get('phi_com_y', -1))
        jx_idx = col_map.get('joystick_x', -1)
        jy_idx = col_map.get('joystick_y', -1)
        time_idx = col_map.get('time', -1)

        self.get_logger().info(
            f"列検出インデックス: time={time_idx}, phi_hum={phi_hum_idx}, "
            f"target_roll={target_roll_idx}, joystick_x={jx_idx}, joystick_y={jy_idx}"
        )

        for line_num, row in enumerate(reader, start=2):
            if not row:
                continue
            try:
                t = float(row[time_idx]) if time_idx >= 0 and time_idx < len(row) else 0.0
                phi_hum = float(row[phi_hum_idx]) if phi_hum_idx >= 0 and phi_hum_idx < len(row) else 0.0
                target_roll = float(row[target_roll_idx]) if target_roll_idx >= 0 and target_roll_idx < len(row) else 0.0
                jx = float(row[jx_idx]) if jx_idx >= 0 and jx_idx < len(row) else 1024.0
                jy = float(row[jy_idx]) if jy_idx >= 0 and jy_idx < len(row) else 512.0

                self.data_rows.append({
                    'time': t,
                    'phi_hum': phi_hum,
                    'target_roll': target_roll,
                    'joystick_x': jx,
                    'joystick_y': jy
                })
            except (ValueError, IndexError) as e:
                continue

        self.get_logger().info(f"合計 {len(self.data_rows)} 行のCSVデータを正常に読み込みました。")

    def timer_callback(self):
        # 開始遅延の確認
        elapsed = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        if elapsed < self.start_delay_sec:
            return

        # RLS更新フラグを初回のみ明示的に送信（あるいは定期送信）
        if self.publish_update_enabled and not self.update_enabled_sent:
            update_msg = Bool()
            update_msg.data = True
            self.update_enabled_pub.publish(update_msg)
            self.update_enabled_sent = True
            self.get_logger().info("RLSパラメータ更新を有効化しました (/rls/update_enabled = True)")

        if not self.data_rows:
            return

        if self.current_index >= len(self.data_rows):
            if self.loop:
                self.current_index = 0
                self.get_logger().info("[CSV Replay] ループ再生のため先頭に戻ります。")
            else:
                self.get_logger().info("[CSV Replay] 全ステップの再生が完了しました。")
                self.timer.cancel()
                return

        row = self.data_rows[self.current_index]

        # 1. ジョイスティック物理駆動用 (MOZA FFB向け target_roll)
        if self.publish_target_roll:
            target_val = row['phi_hum'] if self.target_roll_source == 'phi_hum' else row['target_roll']
            # moza_joystick_bridge_nodeはY軸を反転して読み取るため、
            # phi_humをそのままFFBに送ると再現方向が逆になる。
            # invert_target_roll_for_ffb=True のとき符号を反転してFFBへ送ることで
            # 物理ジョイスティックが正しい向きに動き、phi_humが元のCSVと同符号になる。
            ffb_val = -float(target_val) if self.invert_target_roll_for_ffb else float(target_val)
            roll_msg = Float64()
            roll_msg.data = ffb_val
            self.target_roll_pub.publish(roll_msg)

        # 2. ジョイスティック状態直接送信用 (Unity Twist送信用)
        if self.publish_joystick_state:
            state_msg = Float64MultiArray()
            state_msg.data = [
                float(row['joystick_x']),
                float(row['joystick_y']),
                0.0, 0.0, 0.0, 0.0
            ]
            self.joystick_state_pub.publish(state_msg)

        # 定期ログ出力 (10秒ごと / 1000ステップごと)
        if self.current_index % 1000 == 0:
            self.get_logger().info(
                f"[CSV Replay] Step {self.current_index}/{len(self.data_rows)} "
                f"(CSV Time: {row['time']:.2f}s, phi_hum: {row['phi_hum']:.4f}, target_roll: {row['target_roll']:.4f})"
            )

        self.current_index += 1


def main(args=None):
    rclpy.init(args=args)
    node = JoystickCsvReplayNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
