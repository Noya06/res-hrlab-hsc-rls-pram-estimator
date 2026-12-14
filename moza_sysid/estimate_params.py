#!/usr/bin/env python3
"""
MOZA FFB対応ジョイスティック（左右軸 / ロール軸）システム同定・交差検証プログラム

推定用 CSV (train) から最小二乗法で以下のモデルの正規化パラメータ
[J', C', K', tau_c', d_0'] を推定し、検証用 CSV (val) に対して
  1. 順動力学検証: 検証データの入力 u(t) を時間積分して求めた予測角度 theta_hat(t) と実測角度 theta(t) の比較
  2. 逆動力学検証: 検証データの運動状態から逆算した予測入力 u_hat(t) と実測入力 u(t) の比較
を行い、交差検証の決定係数 R^2・RMSE および角度比較グラフ（16:9）を出力する。

--csv / --val-csv をともに省略した場合は、データディレクトリ内の
「一つ前のCSV」で推定し、「最新のCSV」で交差検証を行う。

    J' * theta_ddot + C' * theta_dot + K' * theta + tau_c' * sgn(theta_dot) + d_0' = u(t)
"""

import argparse
import csv
import math
import os
import sys
from pathlib import Path

import matplotlib
if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
    matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import butter, filtfilt

# ==============================================================================
# デフォルト設定
# ==============================================================================
THETA_LIMIT = 0.32    # [rad] 有効データ抽出のしきい値 (abs(theta) < THETA_LIMIT)
VEL_EPS = 1e-3        # [rad/s] 順動力学シミュレーション時のクーロン摩擦平滑化幅
LPF_CUTOFF_HZ = 10.0  # [Hz] ゼロ位相ローパスフィルタのカットオフ周波数 (0以下で無効)
LPF_ORDER = 4         # Butterworth フィルタ次数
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


def compute_derivatives(
    t: np.ndarray,
    theta: np.ndarray,
    cutoff_hz: float = LPF_CUTOFF_HZ,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    等間隔リサンプリングとゼロ位相ローパスフィルタを適用し、
    平滑化済みの (theta, theta_dot, theta_ddot) を返す。cutoff_hz <= 0 の場合はフィルタなし。
    """
    if cutoff_hz <= 0.0:
        theta_dot = np.gradient(theta, t)
        theta_ddot = np.gradient(theta_dot, t)
        return theta.copy(), theta_dot, theta_ddot

    dt_uni = float(np.median(np.diff(t)))
    nyq = 0.5 / dt_uni
    if cutoff_hz >= nyq:
        raise ValueError(
            f"cutoff_hz ({cutoff_hz} Hz) はナイキスト周波数 ({nyq:.1f} Hz) 未満にしてください。"
        )

    n_uni = int(round((t[-1] - t[0]) / dt_uni)) + 1
    t_uni = np.linspace(t[0], t[-1], n_uni)
    theta_uni = np.interp(t_uni, t, theta)

    b, a = butter(LPF_ORDER, cutoff_hz / nyq, btype="low")
    theta_filt_uni = filtfilt(b, a, theta_uni)

    dt_actual = float(t_uni[1] - t_uni[0])
    theta_dot_uni = np.gradient(theta_filt_uni, dt_actual)
    theta_ddot_uni = np.gradient(theta_dot_uni, dt_actual)

    return (
        np.interp(t, t_uni, theta_filt_uni),
        np.interp(t, t_uni, theta_dot_uni),
        np.interp(t, t_uni, theta_ddot_uni),
    )


def extract_valid_samples(
    t: np.ndarray,
    u: np.ndarray,
    theta: np.ndarray,
    theta_dot: np.ndarray,
    theta_ddot: np.ndarray,
    theta_limit: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """abs(theta) < theta_limit および有限値条件を満たす有効範囲のデータのみを抽出する。"""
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


def build_regressor_matrix(
    theta: np.ndarray,
    theta_dot: np.ndarray,
    theta_ddot: np.ndarray,
) -> np.ndarray:
    """運動方程式の回帰行列 Phi = [theta_ddot, theta_dot, theta, sgn(theta_dot), 1] を構築する。"""
    return np.column_stack(
        [
            theta_ddot,
            theta_dot,
            theta,
            np.sign(theta_dot),
            np.ones_like(theta),
        ]
    )


def compute_fit_metrics(y_true: np.ndarray, y_pred: np.ndarray) -> tuple[float, float]:
    """実測値 y_true と予測値 y_pred から決定係数 R^2 と RMSE を計算する。"""
    if not np.all(np.isfinite(y_pred)):
        return float("nan"), float("nan")
    ss_res = float(np.sum((y_true - y_pred) ** 2))
    ss_tot = float(np.sum((y_true - np.mean(y_true)) ** 2))
    r2 = 1.0 - (ss_res / ss_tot) if ss_tot > 0.0 else float("nan")
    rmse = float(np.sqrt(np.mean((y_true - y_pred) ** 2)))
    return r2, rmse


def estimate_parameters_ols(
    u: np.ndarray,
    theta: np.ndarray,
    theta_dot: np.ndarray,
    theta_ddot: np.ndarray,
) -> np.ndarray:
    """最小二乗法により [J', C', K', tau_c', d_0'] を推定して返す。"""
    phi = build_regressor_matrix(theta, theta_dot, theta_ddot)
    params, _, _, _ = np.linalg.lstsq(phi, u, rcond=None)
    return params


def simulate_forward_dynamics(
    t: np.ndarray,
    u: np.ndarray,
    theta0: float,
    theta_dot0: float,
    params: np.ndarray,
    vel_eps: float = VEL_EPS,
) -> tuple[np.ndarray, np.ndarray]:
    """
    推定パラメータ [J', C', K', tau_c', d_0'] と実測入力 u(t) から、
    4次ルンゲ・クッタ法（RK4）で順動力学シミュレーションを行い、
    予測角度 theta_hat(t) と予測角速度 theta_dot_hat(t) を算出する。
    """
    j_p, c_p, k_p, tau_c_p, d0_p = (float(x) for x in params)
    if abs(j_p) < 1e-12:
        raise ValueError(f"推定された慣性パラメータ J'={j_p} がゼロに近すぎるため積分できません。")

    n = len(t)
    theta_hat = np.empty(n, dtype=float)
    theta_dot_hat = np.empty(n, dtype=float)

    th = float(theta0)
    th_dot = float(theta_dot0)
    theta_hat[0] = th
    theta_dot_hat[0] = th_dot

    def accel(angle: float, omega: float, u_val: float) -> float:
        if vel_eps > 0.0:
            friction = tau_c_p * math.tanh(omega / vel_eps)
        else:
            friction = tau_c_p * (1.0 if omega > 0.0 else (-1.0 if omega < 0.0 else 0.0))
        return (u_val - c_p * omega - k_p * angle - friction - d0_p) / j_p

    for i in range(n - 1):
        dt = float(t[i + 1] - t[i])
        if dt <= 0.0:
            theta_hat[i + 1] = th
            theta_dot_hat[i + 1] = th_dot
            continue

        u0 = float(u[i])
        u1 = float(u[i + 1])
        u_mid = 0.5 * (u0 + u1)

        k1_th = th_dot
        k1_om = accel(th, th_dot, u0)

        k2_th = th_dot + 0.5 * dt * k1_om
        k2_om = accel(th + 0.5 * dt * k1_th, k2_th, u_mid)

        k3_th = th_dot + 0.5 * dt * k2_om
        k3_om = accel(th + 0.5 * dt * k2_th, k3_th, u_mid)

        k4_th = th_dot + dt * k3_om
        k4_om = accel(th + dt * k3_th, k4_th, u1)

        th += (dt / 6.0) * (k1_th + 2.0 * k2_th + 2.0 * k3_th + k4_th)
        th_dot += (dt / 6.0) * (k1_om + 2.0 * k2_om + 2.0 * k3_om + k4_om)

        theta_hat[i + 1] = th
        theta_dot_hat[i + 1] = th_dot

    return theta_hat, theta_dot_hat


def evaluate_on_dataset(
    csv_path: Path,
    params: np.ndarray,
    theta_limit: float,
    vel_eps: float,
    cutoff_hz: float,
) -> dict[str, np.ndarray | float | int]:
    """指定されたCSVデータセットに対して推定パラメータを適用し、順・逆動力学の予測と評価指標を計算する。"""
    t, u, theta_raw = load_csv_data(csv_path)
    theta, theta_dot, theta_ddot = compute_derivatives(t, theta_raw, cutoff_hz)
    t_v, u_v, theta_v, theta_dot_v, theta_ddot_v = extract_valid_samples(
        t, u, theta, theta_dot, theta_ddot, theta_limit
    )

    # 逆動力学予測
    phi_v = build_regressor_matrix(theta_v, theta_dot_v, theta_ddot_v)
    u_hat = phi_v @ params
    r2_u, rmse_u = compute_fit_metrics(u_v, u_hat)

    # 順動力学シミュレーション予測
    theta_hat, _ = simulate_forward_dynamics(
        t=t_v,
        u=u_v,
        theta0=float(theta_v[0]),
        theta_dot0=float(theta_dot_v[0]),
        params=params,
        vel_eps=vel_eps,
    )
    r2_theta, rmse_theta = compute_fit_metrics(theta_v, theta_hat)

    return {
        "total_samples": len(u),
        "used_samples": len(u_v),
        "t": t_v,
        "u": u_v,
        "u_hat": u_hat,
        "theta": theta_v,
        "theta_hat": theta_hat,
        "r2_u": r2_u,
        "rmse_u": rmse_u,
        "r2_theta": r2_theta,
        "rmse_theta": rmse_theta,
    }


def plot_comparison(
    eval_res: dict[str, np.ndarray | float | int],
    params: np.ndarray,
    train_name: str,
    val_name: str,
    is_cross_val: bool,
    output_plot: Path,
    show_plot: bool,
) -> None:
    """検証データに対する実測角度 vs 予測角度の比較グラフ（16:9）を描画・保存する。"""
    t = np.asarray(eval_res["t"])
    theta = np.asarray(eval_res["theta"])
    theta_hat = np.asarray(eval_res["theta_hat"])
    r2_theta = float(eval_res["r2_theta"])

    j_p, c_p, k_p, tau_c_p, d0_p = params
    fig, ax = plt.subplots(figsize=(16, 9))

    mode_label = (
        f"Cross-Validation (Train: {train_name} -> Val: {val_name})"
        if is_cross_val
        else f"Self-Validation ({val_name})"
    )

    ax.plot(t, theta, color="tab:green", label=r"Measured $\theta(t)$", linewidth=1.6, alpha=0.85)
    ax.plot(
        t,
        theta_hat,
        color="tab:orange",
        label=rf"Simulated $\hat{{\theta}}(t)$ ($R^2_\theta={r2_theta:.4f}$)",
        linewidth=1.5,
        linestyle="--",
    )
    ax.set_xlabel("Time t [s]")
    ax.set_ylabel("Angle theta [rad]")
    ax.set_title(
        f"MOZA Roll Axis {mode_label}\n"
        f"J'={j_p:.2f}, C'={c_p:.2f}, K'={k_p:.2f}, tau_c'={tau_c_p:.2f}, d0'={d0_p:.2f}"
    )
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right")

    fig.tight_layout()
    output_plot.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output_plot, dpi=150)
    print(f"Saved comparison plot to: {output_plot}")

    if show_plot:
        plt.show()
    plt.close(fig)


def resolve_csv_paths(csv_arg: str, val_csv_arg: str) -> tuple[Path, Path]:
    """
    推定用CSV (train_csv) と検証用CSV (val_csv) のパスを解決する。
    両方未指定の場合は、一つ前のCSVを推定用、最新のCSVを検証用とする。
    """
    candidates = sorted(DEFAULT_DATA_DIR.glob("moza_sysid_*.csv"))

    if csv_arg and val_csv_arg:
        train_path = Path(csv_arg)
        val_path = Path(val_csv_arg)
    elif csv_arg and not val_csv_arg:
        train_path = Path(csv_arg)
        val_path = train_path
    elif not csv_arg and val_csv_arg:
        val_path = Path(val_csv_arg)
        other_candidates = [p for p in candidates if p.resolve() != val_path.resolve()]
        if not other_candidates:
            raise FileNotFoundError(
                f"{DEFAULT_DATA_DIR} に検証用とは別の推定用CSVが見つかりません。--csv も指定してください。"
            )
        train_path = other_candidates[-1]
    else:
        if not candidates:
            raise FileNotFoundError(
                f"{DEFAULT_DATA_DIR} に CSV が見つかりません。--csv と --val-csv でファイルを指定してください。"
            )
        if len(candidates) >= 2:
            train_path = candidates[-2]  # 一つ前のファイルで推定
            val_path = candidates[-1]    # 最新のファイルで検証
        else:
            print(
                "WARNING: CSVファイルが1つしか見つからないため、同一ファイルで推定と検証を行います。",
                file=sys.stderr,
            )
            train_path = candidates[-1]
            val_path = candidates[-1]

    if not train_path.exists():
        raise FileNotFoundError(f"推定用CSVが存在しません: {train_path}")
    if not val_path.exists():
        raise FileNotFoundError(f"検証用CSVが存在しません: {val_path}")

    return train_path, val_path


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="MOZA FFB ジョイスティック左右軸パラメータ推定・交差検証プログラム"
    )
    parser.add_argument(
        "--csv",
        default="",
        help="推定（学習）用CSVパス（--val-csv と共に未指定時は「一つ前のCSV」を使用）",
    )
    parser.add_argument(
        "--val-csv",
        default="",
        help="交差検証用CSVパス（--csv と共に未指定時は「最新のCSV」を使用）",
    )
    parser.add_argument(
        "--theta-limit",
        type=float,
        default=THETA_LIMIT,
        help="有効データ抽出しきい値 abs(theta) < THETA_LIMIT [rad]",
    )
    parser.add_argument(
        "--vel-eps",
        type=float,
        default=VEL_EPS,
        help="順動力学シミュレーション時のクーロン摩擦平滑化幅 [rad/s]",
    )
    parser.add_argument(
        "--cutoff-hz",
        type=float,
        default=LPF_CUTOFF_HZ,
        help="ゼロ位相ローパスフィルタのカットオフ周波数 [Hz]（0以下で無効）",
    )
    parser.add_argument("--output-plot", default="", help="比較グラフPNGの保存先")
    parser.add_argument("--no-show", action="store_true", help="GUIウィンドウ表示を行わない")
    return parser


def main() -> None:
    args = build_parser().parse_args()
    train_csv, val_csv = resolve_csv_paths(args.csv, args.val_csv)
    is_cross_val = train_csv.resolve() != val_csv.resolve()

    # 1. 推定用CSV（一つ前のファイル）からパラメータを推定
    t_tr, u_tr, theta_tr_raw = load_csv_data(train_csv)
    theta_tr, theta_dot_tr, theta_ddot_tr = compute_derivatives(
        t_tr, theta_tr_raw, args.cutoff_hz
    )
    _, u_tr_v, theta_tr_v, theta_dot_tr_v, theta_ddot_tr_v = extract_valid_samples(
        t_tr, u_tr, theta_tr, theta_dot_tr, theta_ddot_tr, args.theta_limit
    )
    params = estimate_parameters_ols(
        u_tr_v, theta_tr_v, theta_dot_tr_v, theta_ddot_tr_v
    )
    j_p, c_p, k_p, tau_c_p, d0_p = params

    # 2. 学習データおよび検証データ（最新ファイル）での評価
    train_res = evaluate_on_dataset(
        train_csv, params, args.theta_limit, args.vel_eps, args.cutoff_hz
    )
    val_res = (
        evaluate_on_dataset(
            val_csv, params, args.theta_limit, args.vel_eps, args.cutoff_hz
        )
        if is_cross_val
        else train_res
    )

    lpf_label = f"{args.cutoff_hz:.1f} Hz" if args.cutoff_hz > 0.0 else "OFF"
    print("=" * 68)
    print(f"Train CSV (Est.)   : {train_csv}")
    print(f"  Samples used     : {train_res['used_samples']} / {train_res['total_samples']}")
    print(f"Val CSV   (Eval.)  : {val_csv}")
    print(f"  Samples used     : {val_res['used_samples']} / {val_res['total_samples']}")
    print(f"Zero-Phase LPF     : {lpf_label}")
    print("-" * 68)
    print(f"J'     (Inertia)   : {j_p:.6f}")
    print(f"C'     (Damping)   : {c_p:.6f}")
    print(f"K'     (Spring)    : {k_p:.6f}")
    print(f"tau_c' (Coulomb)   : {tau_c_p:.6f}")
    print(f"d_0'   (Offset)    : {d0_p:.6f}")
    print("-" * 68)
    val_rmse_th = float(val_res["rmse_theta"])
    print(f"[Validation Set: {'Cross-Validation' if is_cross_val else 'Same as Train'}]")
    print(f"  R^2 (theta)      : {float(val_res['r2_theta']):.6f}")
    print(f"  RMSE (theta)     : {val_rmse_th:.6f} rad ({math.degrees(val_rmse_th):.3f} deg)")
    print(f"  R^2 (u)          : {float(val_res['r2_u']):.6f}")
    print(f"  RMSE (u)         : {float(val_res['rmse_u']):.4f}")

    if is_cross_val:
        tr_rmse_th = float(train_res["rmse_theta"])
        print("-" * 68)
        print("[Training Set: Fit Reference]")
        print(f"  R^2 (theta)      : {float(train_res['r2_theta']):.6f}")
        print(f"  RMSE (theta)     : {tr_rmse_th:.6f} rad ({math.degrees(tr_rmse_th):.3f} deg)")
        print(f"  R^2 (u)          : {float(train_res['r2_u']):.6f}")
        print(f"  RMSE (u)         : {float(train_res['rmse_u']):.4f}")
    print("=" * 68)

    suffix = "_cv_fit.png" if is_cross_val else "_fit.png"
    output_plot = (
        Path(args.output_plot)
        if args.output_plot
        else val_csv.with_name(f"{val_csv.stem}{suffix}")
    )
    has_display = bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))
    plot_comparison(
        eval_res=val_res,
        params=params,
        train_name=train_csv.name,
        val_name=val_csv.name,
        is_cross_val=is_cross_val,
        output_plot=output_plot,
        show_plot=(has_display and not args.no_show),
    )


if __name__ == "__main__":
    main()