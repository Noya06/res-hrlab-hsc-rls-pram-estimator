#!/usr/bin/env python3
"""
MOZA FFB対応ジョイスティック（左右軸 / ロール軸）システム同定・検証プログラム

記録された CSV (t, u, theta) から最小二乗法で以下のモデルの正規化パラメータ
[J', C', K', tau_c', d_0'] を推定し、決定係数 R^2 と比較グラフを出力する。

    J' * theta_ddot + C' * theta_dot + K' * theta + tau_c' * sgn(theta_dot) + d_0' = u(t)
"""

import argparse
import csv
import os
from pathlib import Path

import matplotlib
if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
    matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

# ==============================================================================
# デフォルト設定
# ==============================================================================
THETA_LIMIT = 0.32  # [rad] 有効データ抽出のしきい値 (abs(theta) < THETA_LIMIT)
DEFAULT_DATA_DIR = Path(__file__).resolve().parents[3] / "data" / "moza_sysid"


def load_csv_data(csv_path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """CSVから t [s], u, theta [rad] を読み込む。"""
    t_list: list[float] = []
    u_list: list[float] = []
    theta_list: list[float] = []

    with csv_path.open("r", encoding="utf-8", newline="") as f:
        lines = (line for line in f if line.strip() and not line.lstrip().startswith("#"))
        reader = csv.DictReader(lines)
        if reader.fieldnames is None:
            raise ValueError(f"CSVヘッダーが見つかりません: {csv_path}")

        required = {"t", "u", "theta"}
        if not required.issubset(set(reader.fieldnames)):
            raise ValueError(
                f"CSVに必要な列 {sorted(required)} がありません (検出列: {reader.fieldnames})"
            )

        for row in reader:
            t_list.append(float(row["t"]))
            u_list.append(float(row["u"]))
            theta_list.append(float(row["theta"]))

    if len(t_list) < 5:
        raise ValueError(f"データ点数が不足しています ({len(t_list)} 点): {csv_path}")

    return (
        np.asarray(t_list, dtype=float),
        np.asarray(u_list, dtype=float),
        np.asarray(theta_list, dtype=float),
    )


def preprocess_angle(t: np.ndarray, theta: np.ndarray) -> np.ndarray:
    """
    角度信号の前処理を行う関数。

    現時点ではフィルタ処理を一切入れず、そのままの角度 theta を返す。
    将来的にローパスフィルタ（例: scipy.signal.butter + filtfilt 等）を
    追加する場合は、この関数内に実装することで推定パイプライン全体へ適用できる。
    """
    _ = t
    return theta.copy()


def compute_derivatives(t: np.ndarray, theta: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """
    前処理済み角度 theta から数値微分のみで角速度・角加速度を計算する。
    """
    theta_proc = preprocess_angle(t, theta)
    theta_dot = np.gradient(theta_proc, t)
    theta_ddot = np.gradient(theta_dot, t)
    return theta_dot, theta_ddot


def extract_valid_samples(
    t: np.ndarray,
    u: np.ndarray,
    theta: np.ndarray,
    theta_dot: np.ndarray,
    theta_ddot: np.ndarray,
    theta_limit: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """
    abs(theta) < theta_limit および有限値条件を満たす有効範囲のデータのみを抽出する。
    """
    mask = (
        (np.abs(theta) < theta_limit)
        & np.isfinite(t)
        & np.isfinite(u)
        & np.isfinite(theta)
        & np.isfinite(theta_dot)
        & np.isfinite(theta_ddot)
    )
    if not np.any(mask):
        raise ValueError(
            f"abs(theta) < {theta_limit} を満たす有効データがありません。"
        )
    return t[mask], u[mask], theta[mask], theta_dot[mask], theta_ddot[mask]


def estimate_parameters_ols(
    u: np.ndarray,
    theta: np.ndarray,
    theta_dot: np.ndarray,
    theta_ddot: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, float, float]:
    """
    最小二乗法により [J', C', K', tau_c', d_0'] を推定し、予測値 u_hat・R^2・RMSE を返す。
    """
    phi = np.column_stack(
        [
            theta_ddot,
            theta_dot,
            theta,
            np.sign(theta_dot),
            np.ones_like(theta),
        ]
    )
    params, _, _, _ = np.linalg.lstsq(phi, u, rcond=None)
    u_hat = phi @ params

    ss_res = float(np.sum((u - u_hat) ** 2))
    ss_tot = float(np.sum((u - np.mean(u)) ** 2))
    r2 = 1.0 - (ss_res / ss_tot) if ss_tot > 0.0 else float("nan")
    rmse = float(np.sqrt(np.mean((u - u_hat) ** 2)))
    return params, u_hat, r2, rmse


def plot_comparison(
    t: np.ndarray,
    u: np.ndarray,
    u_hat: np.ndarray,
    theta: np.ndarray,
    params: np.ndarray,
    r2: float,
    output_plot: Path,
    show_plot: bool,
) -> None:
    """実測入力 u(t) と予測値 u_hat(t) の比較グラフを描画・保存する。"""
    j_p, c_p, k_p, tau_c_p, d0_p = params
    fig, axes = plt.subplots(3, 1, figsize=(11, 8.5), sharex=True)

    axes[0].plot(t, u, label=r"Measured $u(t)$", linewidth=1.3, alpha=0.85)
    axes[0].plot(t, u_hat, label=r"Predicted $\hat{u}(t)$", linewidth=1.2, linestyle="--")
    axes[0].set_ylabel("Torque Command u")
    axes[0].set_title(
        f"MOZA Roll Axis Identification (R^2 = {r2:.4f}, "
        f"J'={j_p:.2f}, C'={c_p:.2f}, K'={k_p:.2f}, tau_c'={tau_c_p:.2f}, d0'={d0_p:.2f})"
    )
    axes[0].grid(True, alpha=0.3)
    axes[0].legend(loc="upper right")

    residual = u - u_hat
    axes[1].plot(t, residual, color="tab:red", linewidth=1.0, label=r"Residual $u(t) - \hat{u}(t)$")
    axes[1].axhline(0.0, color="black", linewidth=0.8, alpha=0.5)
    axes[1].set_ylabel("Residual")
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(loc="upper right")

    axes[2].plot(t, theta, color="tab:green", linewidth=1.2, label=r"Measured $\theta(t)$ [rad]")
    axes[2].set_xlabel("Time t [s]")
    axes[2].set_ylabel("Angle theta [rad]")
    axes[2].grid(True, alpha=0.3)
    axes[2].legend(loc="upper right")

    fig.tight_layout()
    output_plot.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output_plot, dpi=150)
    print(f"Saved comparison plot to: {output_plot}")

    if show_plot:
        plt.show()
    plt.close(fig)


def resolve_input_csv(csv_arg: str) -> Path:
    if csv_arg:
        path = Path(csv_arg)
        if not path.exists():
            raise FileNotFoundError(f"指定されたCSVが存在しません: {path}")
        return path

    candidates = sorted(DEFAULT_DATA_DIR.glob("moza_sysid_*.csv"))
    if not candidates:
        raise FileNotFoundError(
            f"{DEFAULT_DATA_DIR} に CSV が見つかりません。--csv でファイルを指定してください。"
        )
    return candidates[-1]


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="MOZA FFB ジョイスティック左右軸パラメータ推定・検証プログラム"
    )
    parser.add_argument("--csv", default="", help="入力CSVパス（未指定時は最新の計測CSVを使用）")
    parser.add_argument(
        "--theta-limit",
        type=float,
        default=THETA_LIMIT,
        help="有効データ抽出しきい値 abs(theta) < THETA_LIMIT [rad]",
    )
    parser.add_argument("--output-plot", default="", help="比較グラフPNGの保存先")
    parser.add_argument("--no-show", action="store_true", help="GUIウィンドウ表示を行わない")
    return parser


def main() -> None:
    args = build_parser().parse_args()
    csv_path = resolve_input_csv(args.csv)

    t, u, theta = load_csv_data(csv_path)
    theta_dot, theta_ddot = compute_derivatives(t, theta)
    t_v, u_v, theta_v, theta_dot_v, theta_ddot_v = extract_valid_samples(
        t, u, theta, theta_dot, theta_ddot, args.theta_limit
    )

    params, u_hat, r2, rmse = estimate_parameters_ols(
        u_v, theta_v, theta_dot_v, theta_ddot_v
    )
    j_p, c_p, k_p, tau_c_p, d0_p = params

    print("=" * 60)
    print(f"Input CSV        : {csv_path}")
    print(f"Samples used     : {len(u_v)} / {len(u)} (abs(theta) < {args.theta_limit} rad)")
    print("-" * 60)
    print(f"J'     (Inertia) : {j_p:.6f}")
    print(f"C'     (Damping) : {c_p:.6f}")
    print(f"K'     (Spring)  : {k_p:.6f}")
    print(f"tau_c' (Coulomb) : {tau_c_p:.6f}")
    print(f"d_0'   (Offset)  : {d0_p:.6f}")
    print("-" * 60)
    print(f"R^2              : {r2:.6f}")
    print(f"RMSE             : {rmse:.4f}")
    print("=" * 60)

    output_plot = (
        Path(args.output_plot)
        if args.output_plot
        else csv_path.with_name(f"{csv_path.stem}_fit.png")
    )
    has_display = bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    plot_comparison(
        t=t_v,
        u=u_v,
        u_hat=u_hat,
        theta=theta_v,
        params=params,
        r2=r2,
        output_plot=output_plot,
        show_plot=(has_display and not args.no_show),
    )


if __name__ == "__main__":
    main()
