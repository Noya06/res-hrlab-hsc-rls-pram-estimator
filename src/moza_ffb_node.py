#!/usr/bin/env python3
import math
import errno

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Float64, Bool
from evdev import InputDevice, ecodes, ff

class JoystickFFBNode(Node):
    def __init__(self):
        super().__init__('joystick_ffb_node')

        self.declare_parameter('device_path', '/dev/input/event5')
        device_path = self.get_parameter('device_path').value

        self.device = None
        self.effect_id = None

        self.device = InputDevice(device_path)
        self.get_logger().info(f'Connected to FFB device: {self.device.name} at {device_path}')
        self.setup_ffb_effect()

        self.declare_parameter('target_to_rad_scale', 0.349)
        self.target_to_rad_scale = self.get_parameter('target_to_rad_scale').value
        self.declare_parameter('ref_filter_hz', 8.0)
        self.ref_filter_hz = self.get_parameter('ref_filter_hz').value
        self.declare_parameter('ref_filter_zeta', 0.9)
        self.ref_filter_zeta = self.get_parameter('ref_filter_zeta').value

        self.declare_parameter('j_prime', 58.53)
        self.j_prime = self.get_parameter('j_prime').value
        self.declare_parameter('c_prime', 2761.03)
        self.c_prime = self.get_parameter('c_prime').value
        self.declare_parameter('k_prime', 54583.50)
        self.k_prime = self.get_parameter('k_prime').value
        self.declare_parameter('tau_c_prime', 829.35)
        self.tau_c_prime = self.get_parameter('tau_c_prime').value
        self.declare_parameter('coulomb_vel_thresh', 0.05)
        self.coulomb_vel_thresh = self.get_parameter('coulomb_vel_thresh').value
        self.declare_parameter('d0_prime', 18.43)
        self.d0_prime = self.get_parameter('d0_prime').value

        # 反力の急変を抑える一次ローパス係数と最大反力
        self.declare_parameter('force_filter_alpha', 0.15)
        self.force_filter_alpha = self.get_parameter('force_filter_alpha').value
        self.declare_parameter('max_force_level', 20000)
        self.max_force_level = self.get_parameter('max_force_level').value
        if not 0.0 < self.force_filter_alpha <= 1.0:
            raise ValueError('force_filter_alpha must be in (0, 1]')
        if not 0 < self.max_force_level <= 32767:
            raise ValueError('max_force_level must be in [1, 32767]')
        positive_parameters = {
            'target_to_rad_scale': self.target_to_rad_scale,
            'ref_filter_hz': self.ref_filter_hz,
            'ref_filter_zeta': self.ref_filter_zeta,
            'j_prime': self.j_prime,
            'c_prime': self.c_prime,
            'k_prime': self.k_prime,
            'coulomb_vel_thresh': self.coulomb_vel_thresh,
        }
        for name, value in positive_parameters.items():
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f'{name} must be finite and positive')
        if not math.isfinite(self.tau_c_prime) or self.tau_c_prime < 0.0:
            raise ValueError('tau_c_prime must be finite and non-negative')
        if not math.isfinite(self.d0_prime):
            raise ValueError('d0_prime must be finite')

        # 2次規範フィルタの目標角と速度
        self.theta_d = 0.0
        self.theta_dot_d = 0.0
        self.prev_time = self.get_clock().now()
        self.filtered_level = 0.0

        # RLS更新中 (update_enabled=True) にFFBを停止するかどうかのフラグ
        # 通常の手動運転実験ではTrue、CSV再生・チューニングモード等でジョイスティックを動かしたい場合はFalse
        self.declare_parameter('disable_ffb_on_update', False)
        self.disable_ffb_on_update = self.get_parameter('disable_ffb_on_update').value

        # TrueのときFFBを停止するフラグ（起動直後から止めたい場合は True に変更）
        self.update_enabled = False

        # rclcpp::QoS(1).transient_local() と同等のQoS設定
        transient_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.update_enabled_sub = self.create_subscription(
            Bool,
            '/rls/update_enabled',
            self.update_enabled_callback,
            transient_qos
        )

        self.subscription = self.create_subscription(
            Float64,
            '/joystick/target_roll',
            self.target_roll_callback,
            10
        )
        self.get_logger().info('Joystick FFB node is ready.')

    def setup_ffb_effect(self):
        if self.device is None:
            return

        constant = ff.Constant(level=0)
        direction = 0x4000 
        
        effect = ff.Effect(
            ecodes.FF_CONSTANT, -1, direction,
            ff.Trigger(0, 0),
            ff.Replay(0, 0),
            ff.EffectType(ff_constant_effect=constant)
        )
        
        try:
            self.effect_id = self.device.upload_effect(effect)
            self.device.write(ecodes.EV_FF, self.effect_id, 1)
        except Exception as e:
            self.get_logger().error(f'Failed to upload initial FFB effect: {e}')
            self.device = None 

    def update_enabled_callback(self, msg: Bool):
        self.update_enabled = msg.data
        self.prev_time = self.get_clock().now()
        if self.disable_ffb_on_update and self.update_enabled:
            self.reset_filter_state()
            self.set_ffb_force(0)

    def reset_filter_state(self):
        self.theta_d = 0.0
        self.theta_dot_d = 0.0
        self.filtered_level = 0.0

    def update_reference_filter(self, target_angle: float, dt: float):
        """Advance the second-order reference filter exactly for a held input."""
        wn = 2.0 * math.pi * self.ref_filter_hz
        zeta = self.ref_filter_zeta
        y = self.theta_d - target_angle
        velocity = self.theta_dot_d

        if math.isclose(zeta, 1.0, rel_tol=1e-6):
            decay = math.exp(-wn * dt)
            transient_velocity = velocity + wn * y
            self.theta_d = target_angle + decay * (y + transient_velocity * dt)
            self.theta_dot_d = decay * (
                transient_velocity - wn * (y + transient_velocity * dt)
            )
        elif zeta < 1.0:
            damped_frequency = wn * math.sqrt(1.0 - zeta * zeta)
            decay = math.exp(-zeta * wn * dt)
            sine = math.sin(damped_frequency * dt)
            cosine = math.cos(damped_frequency * dt)
            sine_coefficient = (velocity + zeta * wn * y) / damped_frequency
            self.theta_d = target_angle + decay * (
                y * cosine + sine_coefficient * sine
            )
            self.theta_dot_d = decay * (
                (velocity - zeta * wn * sine_coefficient) * cosine
                - (zeta * wn * y + damped_frequency * sine_coefficient) * sine
            )
        else:
            root = math.sqrt(zeta * zeta - 1.0)
            root_one = -wn * (zeta - root)
            root_two = -wn * (zeta + root)
            coefficient_one = (velocity - root_two * y) / (root_one - root_two)
            coefficient_two = (root_one * y - velocity) / (root_one - root_two)
            decay_one = math.exp(root_one * dt)
            decay_two = math.exp(root_two * dt)
            self.theta_d = target_angle + coefficient_one * decay_one + coefficient_two * decay_two
            self.theta_dot_d = (
                root_one * coefficient_one * decay_one
                + root_two * coefficient_two * decay_two
            )

    def set_ffb_force(self, level: int):
        if self.device is None or self.effect_id is None:
            return

        try:
            if level == 0:
                constant = ff.Constant(level=0)
                effect = ff.Effect(
                    ecodes.FF_CONSTANT, self.effect_id, 0,
                    ff.Trigger(0, 0),
                    ff.Replay(0, 0),
                    ff.EffectType(ff_constant_effect=constant)
                )
                self.device.upload_effect(effect)
                return

            abs_level = abs(level)
            direction = 0xC000 if level > 0 else 0x4000

            constant = ff.Constant(level=abs_level)
            effect = ff.Effect(
                ecodes.FF_CONSTANT, self.effect_id, direction,
                ff.Trigger(0, 0),
                ff.Replay(0, 0),
                ff.EffectType(ff_constant_effect=constant)
            )
            self.device.upload_effect(effect)
            
        except OSError as e:
            if e.errno == errno.ENODEV:
                self.get_logger().warn('MOZA joystick disconnected during operation. Disabling FFB.')
                self.device = None
            else:
                self.get_logger().warn(f'Failed to update FFB effect: {e}')
        except Exception as e:
            self.get_logger().warn(f'Failed to update FFB effect: {e}')

    def target_roll_callback(self, msg):
        if self.device is None or self.effect_id is None:
            return

        current_time = self.get_clock().now()
        target_roll = msg.data
        if not math.isfinite(target_roll):
            self.get_logger().warn('Ignoring non-finite target_roll.')
            return

        # disable_ffb_on_updateがTrueかつupdate_enabledがTrueのときはFFBを動かさない
        if self.disable_ffb_on_update and self.update_enabled:
            self.prev_time = current_time
            self.reset_filter_state()
            return

        # 目標角をradへ換算し、2次フィルタで角度・速度・加速度を生成
        dt = (current_time - self.prev_time).nanoseconds / 1e9
        self.prev_time = current_time
        if dt <= 0.0:
            return

        target_angle = target_roll * self.target_to_rad_scale
        self.update_reference_filter(target_angle, dt)

        wn = 2.0 * math.pi * self.ref_filter_hz
        theta_ddot_d = (
            wn * wn * (target_angle - self.theta_d)
            - 2.0 * self.ref_filter_zeta * wn * self.theta_dot_d
        )
        coulomb_term = self.tau_c_prime * math.tanh(
            self.theta_dot_d / self.coulomb_vel_thresh
        )
        raw_level = int(round(
            self.j_prime * theta_ddot_d
            + self.c_prime * self.theta_dot_d
            + self.k_prime * self.theta_d
            + coulomb_term
            + self.d0_prime
        ))
        
        # 反力を平滑化し、最大反力を制限する。これはFFBだけに適用される。
        self.filtered_level += self.force_filter_alpha * (raw_level - self.filtered_level)
        level = int(max(min(self.filtered_level, self.max_force_level), -self.max_force_level))

        self.set_ffb_force(level)

    def destroy_node(self):
        if self.device is not None and self.effect_id is not None:
            try:
                self.device.write(ecodes.EV_FF, self.effect_id, 0)
                self.device.erase_effect(self.effect_id)
                self.get_logger().info('Erased FFB effect.')
            except Exception as e:
                self.get_logger().error(f'Error while stopping FFB: {e}')
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = JoystickFFBNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()