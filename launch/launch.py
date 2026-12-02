from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 実験・ログ設定
    output_dir_arg = DeclareLaunchArgument(
        'output_dir',
        default_value='/home/hurolab/Programs/hsc_rls_pram_ws/data/datafiles',
        description='CSV出力ディレクトリ',
    )
    robot_state_topic_arg = DeclareLaunchArgument(
        'robot_state_topic',
        default_value='/real_robot/state',
        description='Unityが発行するロボット状態トピック',
    )
    steps_arg = DeclareLaunchArgument(
        'steps',
        default_value='10000',
        description='総シミュレーションステップ数',
    )

    # IOC制御設定
    k2_arg = DeclareLaunchArgument(
        'k_2', default_value='1.0', description='IOC制御ゲイン k2'
    )
    k3_arg = DeclareLaunchArgument(
        'k_3', default_value='0.5', description='IOC制御ゲイン k3'
    )
    ioc_alpha_arg = DeclareLaunchArgument(
        'ioc_alpha',
        default_value='0.05',
        description='IOCの速度方向補正係数 alpha',
    )
    k_w_arg = DeclareLaunchArgument(
        'k_w',
        default_value='1.0',
        description='角速度ゲイン。0.0でジョイスティック操舵による旋回を無効化',
    )
    # RLS-HSC出力設定
    ioc_gain_arg = DeclareLaunchArgument(
        'ioc_gain',
        default_value='1.0',
        description='RLS統合時のIOC出力ゲイン',
    )
    rls_gain_arg = DeclareLaunchArgument(
        'rls_gain',
        default_value='1.0',
        description='RLS統合時のRLS補正出力ゲイン',
    )
    forgetting_factor_arg = DeclareLaunchArgument(
        'forgetting_factor',
        default_value='1.0',
        description='RLS忘却係数 (0 < forgetting_factor <= 1)',
    )

    # 経路追従設定
    path_tracking_arg = DeclareLaunchArgument(
        'use_path_tracking',
        default_value='true',
        description='経路誤差から計算した操舵量をTwistへ使うか',
    )

    # MOZAデバイス設定
    use_moza_arg = DeclareLaunchArgument(
        'use_moza',
        default_value='true',
        description='MOZAのJoystick入力ノードを起動するか',
    )
    use_ffb_arg = DeclareLaunchArgument(
        'use_ffb',
        default_value='true',
        description='MOZAのForce Feedbackノードを起動するか',
    )
    override_constant_forward_speed_arg = DeclareLaunchArgument(
        'override_constant_forward_speed',
        default_value='true',
        description='MOZAの前後入力を無視して固定速度で走行するか',
    )

    # CSV処理・再生設定
    rls_process_csv_arg = DeclareLaunchArgument(
        'rls_process_csv',
        default_value='false',
        description='起動時にCSVでRLSを実行するか',
    )
    csv_replay_mode_arg = DeclareLaunchArgument(
        'csv_replay_mode',
        default_value='false',
        description='記録済みCSVによるジョイスティック再生＆チューニングモードを有効化するか',
    )
    csv_replay_path_arg = DeclareLaunchArgument(
        'csv_replay_path',
        default_value='/home/hurolab/Programs/hsc_rls_pram_ws/data/hum_result_20261120_210608_steps10000.csv',
        description='ジョイスティック再生に使用するCSVファイルパス',
    )
    csv_replay_target_source_arg = DeclareLaunchArgument(
        'csv_replay_target_source',
        default_value='phi_hum',
        description='ジョイスティック駆動に用いる列 (phi_hum または target_roll)',
    )
    csv_replay_direct_joystick_state_arg = DeclareLaunchArgument(
        'csv_replay_direct_joystick_state',
        default_value='false',
        description=(
            'CSVのjoystick_stateを直接Unity送信用に配信するか'
            '(falseの場合はジョイスティックの物理センサ値を使用)'
        ),
    )
    csv_replay_invert_ffb_arg = DeclareLaunchArgument(
        'csv_replay_invert_target_roll_for_ffb',
        default_value='false',
        description=(
            'CSV再現モードでphi_humをFFBへ送る際に符号を反転するか。'
            'moza_joystick_bridge_nodeがY軸を反転しているため、'
            'phi_humをそのままFFBに送ると再現方向が逆になる。'
            'CSV再現モードでphi_humをFFBへ渡す場合はtrueにすること。'
        ),
    )

    # 遅延特徴量のサイクル数。dt=0.01s のため、40 で 0.4秒前の値。
    delay_cycles_L = 40

    # RLS特徴量: (名前, 有効, 列index, スケール, パラメータ名, 初期値)
    feature_settings = [
        ('e2', True, 4, 1.0, 'rls_theta_e2', 0.0),
        ('e3', True, 5, 1.0, 'rls_theta_e3', 0.0),
        ('e2_abs_e2', True, 12, 1.0, 'rls_theta_e2_abs_e2', 0.0),
        ('e3_abs_e3', True, 13, 1.0, 'rls_theta_e3_abs_e3', 0.0),
        ('e2_abs_e3', True, 14, 1.0, 'rls_theta_e2_abs_e3', 0.0),
        ('abs_e2_e3', True, 15, 1.0, 'rls_theta_abs_e2_e3', 0.0),
        ('bias', True, 16, 1.0, 'rls_theta_bias', 0.0),
        ('rho', True, 17, 1.0, 'rls_theta_rho', 0.0),
        ('e2_delay', True, 18, 1.0, 'rls_theta_e2_delay', 0.0),
        ('e3_delay', True, 19, 1.0, 'rls_theta_e3_delay', 0.0),
    ]

    # 有効化された特徴量のみを自動抽出
    active_feature_indices = [item[2] for item in feature_settings if item[1]]
    active_feature_scales = [item[3] for item in feature_settings if item[1]]
    active_parameter_names = [item[4] for item in feature_settings if item[1]]
    active_initial_parameters = [float(item[5]) for item in feature_settings if item[1]]
    active_parameter_count = len(active_feature_indices)

    if active_parameter_count == 0:
        raise ValueError("feature_settings 内で少なくとも1つの特徴量を True に設定してください。")

    # ノード定義
    # IOC計算ノードは/joystick/calc_resultsへ中間データを出力する。
    ioc_calculator_node = Node(
        package='res-hr-simulate-hsc-ros2-unity',
        executable='ioc_calculator_node',
        name='ioc_calculator_node',
        parameters=[{
            'k_2': LaunchConfiguration('k_2'),
            'k_3': LaunchConfiguration('k_3'),
            'alpha': LaunchConfiguration('ioc_alpha'),
            'k_w': LaunchConfiguration('k_w'),
        }],
        output='screen',
    )

    # IOC計算結果とUnity状態を収集し、実験結果をCSVへ保存する。
    csv_logger_node = Node(
        package='res-hr-simulate-hsc-ros2-unity',
        executable='csv_logger_node',
        name='csv_logger_node',
        parameters=[{
            'output_dir': LaunchConfiguration('output_dir'),
            'robot_state_topic': LaunchConfiguration('robot_state_topic'),
        }],
        output='screen',
    )

    # Linux input deviceから操舵・前後軸を読み取る。
    moza_joystick_bridge_node = Node(
        package='res-hr-simulate-hsc-ros2-unity',
        executable='moza_joystick_bridge_node',
        name='moza_joystick_bridge_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_moza')),
    )

    # MOZA FFB: /joystick/target_rollを反力指令へ変換して送信する。
    moza_ffb_node = Node(
        package='res-hr-simulate-hsc-ros2-unity',
        executable='moza_ffb_node',
        name='moza_ffb_node',
        parameters=[{
            # FFBの比例・微分ゲインと安全側の出力制限
            'p_gain': 20000.0,
            'd_gain': 0.0,
            'force_filter_alpha': 1.0,  # 1.0でフィルタなし
            'max_force_level': 30000,  # 最大出力レベル(0-32767)
            'disable_ffb_on_update': True,  # トリガー押下中はRLS更新を行い、FFBを停止
        }],
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_ffb')),
    )

    # /joystick/calc_resultsから特徴量を逐次推定し、thetaを/rls/thetaへ出力。
    rls_estimator_node = Node(
        package='res-hr-simulate-hsc-ros2-unity',
        executable='rls_estimator_node',
        name='rls_estimator_node',
        parameters=[{
            'forgetting_factor': LaunchConfiguration('forgetting_factor'),
        }],
        output='screen',
    )

    # 通常モード: target_rollを/joystick/target_rollへ配信。
    rlshsc_integrator_node_normal = Node(
        package='res-hr-simulate-hsc-ros2-unity',
        executable='rlshsc_integrator_node',
        name='rlshsc_integrator_node',
        output='screen',
        condition=UnlessCondition(LaunchConfiguration('csv_replay_mode')),
    )

    # CSV再生時はjoystick_csv_replay_nodeとの競合を避けてリマップする。
    rlshsc_integrator_node_replay = Node(
        package='res-hr-simulate-hsc-ros2-unity',
        executable='rlshsc_integrator_node',
        name='rlshsc_integrator_node',
        remappings=[
            ('/joystick/target_roll', '/rlshsc/target_roll'),
        ],
        output='screen',
        condition=IfCondition(LaunchConfiguration('csv_replay_mode')),
    )

    # 記録済みCSVを再生してジョイスティックを動かし、チューニングする。
    joystick_csv_replay_node = Node(
        package='res-hr-simulate-hsc-ros2-unity',
        executable='joystick_csv_replay_node',
        name='joystick_csv_replay_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('csv_replay_mode')),
    )

    # 引数を先に登録し、その後に各ノードを起動する。
    return LaunchDescription([
        # 実験・ログ設定
        output_dir_arg,
        robot_state_topic_arg,
        steps_arg,

        # IOC制御設定
        k2_arg,
        k3_arg,
        ioc_alpha_arg,
        k_w_arg,

        # RLS-HSC出力設定
        ioc_gain_arg,
        rls_gain_arg,
        forgetting_factor_arg,

        # 経路追従設定
        path_tracking_arg,

        # MOZAデバイス設定
        use_moza_arg,
        use_ffb_arg,
        override_constant_forward_speed_arg,

        # CSV処理・再生設定
        rls_process_csv_arg,
        csv_replay_mode_arg,
        csv_replay_path_arg,
        csv_replay_target_source_arg,
        csv_replay_direct_joystick_state_arg,
        csv_replay_invert_ffb_arg,

        # ノード
        ioc_calculator_node,
        csv_logger_node,
        moza_joystick_bridge_node,
        moza_ffb_node,
        rls_estimator_node,
        rlshsc_integrator_node_normal,
        rlshsc_integrator_node_replay,
        joystick_csv_replay_node,
    ])