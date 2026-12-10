#!/usr/bin/env python3
"""
MOZA FFB対応ジョイスティック（左右軸 / ロール軸）システム同定用データ取得プログラム

moza_ffb_node.py と同様に evdev (FF_CONSTANT) を用いて励起信号を送信し、
サンプリング周期ごとにタイムスタンプ t [s]、入力指令 u(t)、角度 theta(t) [rad] を
CSVファイルへ記録する。安全のため abs(theta) >= THETA_LIMIT で即座に停止する。
"""

import argparse
import csv
import errno
import math
import signal
import sys
import time
from datetime import datetime
from pathlib import Path

from evdev import InputDevice, ecodes, ff

# ==============================================================================
# 調整可能なデフォルト設定（必要に応じてここを直接編集するかCLI引数で上書き）
# ==============================================================================
DEVICE_PATH = "/dev/input/event5"
AXIS_CODE = ecodes.ABS_X  # MOZA AB9 の左右軸（ロール軸）

# 角度変換設定（MOZA AB9 の物理可動範囲は左右 ±20 deg ≈ ±0.3491 rad）
AXIS_CENTER = 32767.5
AXIS_SCALE = 32767.5
MAX_TRAVEL_RAD = math.radians(20.0)

# 安全設定
THETA_LIMIT = 0.32        # [rad] 安全停止しきい値（約 ±18.3 deg, 物理端 ±20 deg の内側）
MAX_FORCE_LEVEL = 30000   # FF_CONSTANT 最大指令値（1〜32767, moza_ffb_node.py 準拠）

# サンプリング・計測時間設定
SAMPLE_RATE_HZ = 100.0    # [Hz] 100〜500 Hz 程度で調整可能
DURATION_SEC = 15.0       # [s] 励起信号の計測時間
TAPER_SEC = 0.3           # [s] 終了時の滑らかなゼロ復帰時間

# 励起信号設定
SIGNAL_TYPE = "chirp"     # "chirp"（対数チャープ）または "multisine"（マルチサイン）
AMPLITUDE = 15000.0       # トルク指令振幅（FF_CONSTANT level: 0〜MAX_FORCE_LEVEL）
F_MIN_HZ = 0.2            # [Hz] 最低周波数
F_MAX_HZ = 5.0            # [Hz] 最高周波数
MULTISINE_COMPONENTS = 15 # multisine 使用時の周波数成分数

DEFAULT_OUTPUT_DIR = Path(__file__).resolve().parents[3] / "data" / "moza_sysid"


class MozaFFBCollector:
    """MOZA FFBジョイスティックを励起駆動し、角度と入力指令を記録するクラス。"""

    def __init__(
        self,
        device_path: str,
        max_force_level: int = MAX_FORCE_LEVEL,
        max_travel_rad: float = MAX_TRAVEL_RAD,
    ) -> None:
        if not 0 < max_force_level <= 32767:
            raise ValueError("max_force_level must be in [1, 32767]")
        if max_travel_rad <= 0.0:
            raise ValueError("max_travel_rad must be positive")

        self.device_path = device_path
        self.max_force_level = int(max_force_level)
        self.max_travel_rad = float(max_travel_rad)
        self.device: InputDevice | None = None
        self.effect_id: int | None = None

        self.device = InputDevice(self.device_path)
        print(f"Connected to FFB device: {self.device.name} at {self.device_path}")
        self._setup_axis_scaling()
        self.setup_ffb_effect()

    def _setup_axis_scaling(self) -> None:
        info = self.device.absinfo(AXIS_CODE)
        self.axis_min = float(info.min)
        self.axis_max = float(info.max)
        self.axis_center = 0.5 * (self.axis_min + self.axis_max)
        self.axis_scale = 0.5 * (self.axis_max - self.axis_min)
        if self.axis_scale <= 0.0:
            self.axis_center = AXIS_CENTER
            self.axis_scale = AXIS_SCALE

    def setup_ffb_effect(self) -> None:
        """moza_ffb_node.py と同様に FF_CONSTANT エフェクトを登録・有効化する。"""
        if self.device is None:
            return

        constant = ff.Constant(level=0)
        direction = 0x4000
        effect = ff.Effect(
            ecodes.FF_CONSTANT,
            -1,
            direction,
            ff.Trigger(0, 0),
            ff.Replay(0, 0),
            ff.EffectType(ff_constant_effect=constant),
        )
        self.effect_id = self.device.upload_effect(effect)
        self.device.write(ecodes.EV_FF, self.effect_id, 1)

    def read_theta_rad(self) -> float:
        """現在の左右軸角度 theta [rad] を取得する（+level で正方向）。"""
        if self.device is None:
            raise RuntimeError("Device is not connected.")
        raw = float(self.device.absinfo(AXIS_CODE).value)
        normalized = (raw - self.axis_center) / self.axis_scale
        return normalized * self.max_travel_rad

    def set_ffb_force(self, level: int) -> None:
        """moza_ffb_node.py に準拠した FF_CONSTANT 指令送信。"""
        if self.device is None or self.effect_id is None:
            return

        clamped = int(max(min(level, self.max_force_level), -self.max_force_level))
        try:
            if clamped == 0:
                constant = ff.Constant(level=0)
                effect = ff.Effect(
                    ecodes.FF_CONSTANT,
                    self.effect_id,
                    0,
                    ff.Trigger(0, 0),
                    ff.Replay(0, 0),
                    ff.EffectType(ff_constant_effect=constant),
                )
                self.device.upload_effect(effect)
                return

            abs_level = abs(clamped)
            direction = 0xC000 if clamped > 0 else 0x4000
            constant = ff.Constant(level=abs_level)
            effect = ff.Effect(
                ecodes.FF_CONSTANT,
                self.effect_id,
                direction,
                ff.Trigger(0, 0),
                ff.Replay(0, 0),
                ff.EffectType(ff_constant_effect=constant),
            )
            self.device.upload_effect(effect)
        except OSError as exc:
            if exc.errno == errno.ENODEV:
                print("WARNING: MOZA joystick disconnected during operation.", file=sys.stderr)
                self.device = None
            else:
                raise

    def close(self) -> None:
        """終了時に必ず反力を 0 にして FFB エフェクトを解放する。"""
        if self.device is not None and self.effect_id is not None:
            try:
                self.set_ffb_force(0)
            except Exception:
                pass
            try:
                self.device.write(ecodes.EV_FF, self.effect_id, 0)
                self.device.erase_effect(self.effect_id)
                print("Erased FFB effect safely.")
            except Exception as exc:
                print(f"Error while stopping FFB: {exc}", file=sys.stderr)
            finally:
                self.effect_id = None


def generate_excitation_value(
    t: float,
    duration_sec: float,
    signal_type: str,
    amplitude: float,
    f_min_hz: float,
    f_max_hz: float,
    taper_sec: float = TAPER_SEC,
    multisine_components: int = MULTISINE_COMPONENTS,
) -> float:
    """時刻 t [s] における励起トルク指令 u(t) を計算する。"""
    if t < 0.0 or t >= duration_sec:
        return 0.0

    if signal_type == "chirp":
        # 対数チャープ（t=0 で sin(0)=0 から滑らかに開始）
        if abs(f_max_hz - f_min_hz) < 1e-9 or f_min_hz <= 0.0:
            phase = 2.0 * math.pi * f_min_hz * t
        else:
            k = (f_max_hz / f_min_hz) ** (1.0 / duration_sec)
            phase = 2.0 * math.pi * f_min_hz * (k**t - 1.0) / math.log(k)
        raw_u = amplitude * math.sin(phase)
    elif signal_type == "multisine":
        # Schroeder位相によるクレストファクタ低減マルチサイン
        freqs = [
            f_min_hz + (f_max_hz - f_min_hz) * i / max(1, multisine_components - 1)
            for i in range(multisine_components)
        ]
        n = len(freqs)
        total = 0.0
        for idx, freq in enumerate(freqs):
            phase_offset = -math.pi * idx * (idx + 1) / n
            total += math.sin(2.0 * math.pi * freq * t + phase_offset)
        # 振幅が amplitude 前後に収まるよう正規化
        raw_u = amplitude * (total / math.sqrt(n)) * 0.7
        # 開始時の急変を抑える立ち上げ窓
        if taper_sec > 0.0 and t < taper_sec:
            raw_u *= 0.5 * (1.0 - math.cos(math.pi * t / taper_sec))
    else:
        raise ValueError(f"Unsupported signal_type: {signal_type}")

    # 終了直前の滑らかなゼロ復帰窓
    if taper_sec > 0.0 and t > duration_sec - taper_sec:
        rem = max(0.0, duration_sec - t)
        raw_u *= 0.5 * (1.0 - math.cos(math.pi * rem / taper_sec))

    return raw_u


def run_collection(args: argparse.Namespace) -> Path:
    output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    if args.output_csv:
        csv_path = Path(args.output_csv)
        csv_path.parent.mkdir(parents=True, exist_ok=True)
    else:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_path = output_dir / f"moza_sysid_{args.signal_type}_{stamp}.csv"

    collector = MozaFFBCollector(
        device_path=args.device,
        max_force_level=args.max_force_level,
        max_travel_rad=args.max_travel_rad,
    )

    stop_requested = False

    def _signal_handler(signum, _frame):
        nonlocal stop_requested
        stop_requested = True
        print(f"\nSignal {signum} received. Stopping safely...", file=sys.stderr)

    prev_sigint = signal.signal(signal.SIGINT, _signal_handler)
    prev_sigterm = signal.signal(signal.SIGTERM, _signal_handler)

    rows: list[tuple[float, float, float]] = []
    safety_tripped = False
    trip_theta = 0.0

    try:
        theta0 = collector.read_theta_rad()
        if abs(theta0) >= args.theta_limit:
            raise RuntimeError(
                f"Initial angle theta={theta0:.4f} rad already exceeds "
                f"THETA_LIMIT={args.theta_limit:.4f} rad. Center the joystick first."
            )

        print(
            f"Starting excitation: signal={args.signal_type}, "
            f"amp={args.amplitude:.1f}, freq=[{args.f_min_hz}, {args.f_max_hz}] Hz, "
            f"fs={args.sample_rate_hz:.1f} Hz, duration={args.duration_sec:.1f} s, "
            f"THETA_LIMIT={args.theta_limit:.3f} rad"
        )

        dt = 1.0 / args.sample_rate_hz
        t_start = time.perf_counter()
        next_tick = t_start

        while not stop_requested:
            now = time.perf_counter()
            t = now - t_start
            if t >= args.duration_sec:
                break

            theta = collector.read_theta_rad()
            if abs(theta) >= args.theta_limit:
                collector.set_ffb_force(0)
                safety_tripped = True
                trip_theta = theta
                rows.append((t, 0.0, theta))
                print(
                    f"[SAFETY STOP] |theta|={abs(theta):.4f} >= THETA_LIMIT={args.theta_limit:.4f} rad "
                    f"at t={t:.3f} s. Torque cut to 0.",
                    file=sys.stderr,
                )
                break

            u_raw = generate_excitation_value(
                t=t,
                duration_sec=args.duration_sec,
                signal_type=args.signal_type,
                amplitude=args.amplitude,
                f_min_hz=args.f_min_hz,
                f_max_hz=args.f_max_hz,
            )
            u_cmd = float(int(round(max(min(u_raw, args.max_force_level), -args.max_force_level))))
            collector.set_ffb_force(int(u_cmd))
            rows.append((t, u_cmd, theta))

            next_tick += dt
            sleep_sec = next_tick - time.perf_counter()
            if sleep_sec > 0.0:
                time.sleep(sleep_sec)

        collector.set_ffb_force(0)
    finally:
        collector.close()
        signal.signal(signal.SIGINT, prev_sigint)
        signal.signal(signal.SIGTERM, prev_sigterm)

    with csv_path.open("w", newline="", encoding="utf-8") as f:
        f.write(f"# device={args.device}, signal_type={args.signal_type}, ")
        f.write(f"amplitude={args.amplitude}, f_min_hz={args.f_min_hz}, f_max_hz={args.f_max_hz}, ")
        f.write(f"sample_rate_hz={args.sample_rate_hz}, theta_limit={args.theta_limit}, ")
        f.write(f"max_travel_rad={args.max_travel_rad:.6f}, safety_tripped={safety_tripped}\n")
        writer = csv.writer(f)
        writer.writerow(["t", "u", "theta"])
        writer.writerows(rows)

    thetas = [r[2] for r in rows] if rows else [0.0]
    print(
        f"Saved {len(rows)} samples to {csv_path} "
        f"(theta range: [{min(thetas):+.4f}, {max(thetas):+.4f}] rad, "
        f"safety_tripped={safety_tripped}"
        + (f", trip_theta={trip_theta:+.4f}" if safety_tripped else "")
        + ")"
    )
    return csv_path


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="MOZA FFB ジョイスティック左右軸の励起信号印加・CSV記録プログラム"
    )
    parser.add_argument("--device", default=DEVICE_PATH, help="evdev デバイスパス")
    parser.add_argument(
        "--signal-type",
        choices=["chirp", "multisine"],
        default=SIGNAL_TYPE,
        help="励起信号の種類",
    )
    parser.add_argument("--amplitude", type=float, default=AMPLITUDE, help="トルク指令振幅 (FF_CONSTANT level)")
    parser.add_argument("--f-min-hz", type=float, default=F_MIN_HZ, help="最低周波数 [Hz]")
    parser.add_argument("--f-max-hz", type=float, default=F_MAX_HZ, help="最高周波数 [Hz]")
    parser.add_argument("--sample-rate-hz", type=float, default=SAMPLE_RATE_HZ, help="サンプリング周波数 [Hz]")
    parser.add_argument("--duration-sec", type=float, default=DURATION_SEC, help="計測時間 [s]")
    parser.add_argument("--theta-limit", type=float, default=THETA_LIMIT, help="安全停止角度しきい値 [rad]")
    parser.add_argument("--max-force-level", type=int, default=MAX_FORCE_LEVEL, help="最大FF_CONSTANT指令値 (<=32767)")
    parser.add_argument("--max-travel-rad", type=float, default=MAX_TRAVEL_RAD, help="全スケール角度片側幅 [rad]")
    parser.add_argument("--output-dir", default=str(DEFAULT_OUTPUT_DIR), help="CSV出力ディレクトリ")
    parser.add_argument("--output-csv", default="", help="出力CSVファイルパス（指定時はoutput-dirより優先）")
    return parser


def main() -> None:
    args = build_parser().parse_args()
    run_collection(args)


if __name__ == "__main__":
    main()
