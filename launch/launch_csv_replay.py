#!/usr/bin/env python3
from pathlib import Path
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

# デフォルトで使用するCSVファイルパス（コード中で明示的に指定）
DEFAULT_CSV_PATH = '/home/hurolab/Programs/hsc_rls_pram_ws/data/hum_result_20261120_210608_steps10000.csv'


def generate_launch_description():
    """
    記録済みCSV (hum_result_20261120_210608_steps10000.csv) を用いて
    ジョイスティックを動かし（FFB）、機体を走行させてRLSパラメータのオンラインチューニングを行う起動ファイル。
    """
    launch_py = Path(__file__).resolve().parent / 'launch.py'

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_py)),
            launch_arguments={
                'csv_replay_mode': 'true',
                'csv_replay_path': DEFAULT_CSV_PATH,
                'csv_replay_target_source': 'phi_hum',
                'csv_replay_direct_joystick_state': 'false',
                # moza_joystick_bridge_nodeがY軸を反転しているため、
                # phi_humをFFBへ送る際は符号を反転しないと再現方向が逆になる。
                # 通常モードはシステム全体で整合済みのためデフォルトfalseだが、
                # CSV再現モードではtrueが必要。
                'csv_replay_invert_target_roll_for_ffb': 'true',
                'rls_update_enabled': 'true',
            }.items(),
        )
    ])
