#!/usr/bin/env python3
"""target_roll と phi_hum の追従性を多角的に比較可視化するスクリプト。"""

import argparse
from pathlib import Path
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# ---------------------------------------------------------
# 評価対象のCSV指定（コード内で変更する場合はここを編集）
# 相対パスは workspace/data からの相対（例: 'datafiles/result_20261213_202805_steps10000.csv'）
# None にすると最新の result_*.csv を自動選択します
# ---------------------------------------------------------
TARGET_CSV = 'datafiles/follow_補正_result_20261214_183539_steps10000.csv'

PLOT_PATTERNS = 'all'
ALL_PATTERNS = ('timeseries', 'zoom', 'overview')


def resolve_csv_path(workspace_dir: Path, csv_spec: str | Path | None) -> Path:
    """評価対象の result_*.csv パスを解決する。"""
    data_dir = workspace_dir / 'data'
    if csv_spec:
        p = Path(csv_spec)
        if p.is_absolute() or p.is_file():
            return p
        return data_dir / p

    candidates = sorted(data_dir.rglob('result_*.csv'))
    if not candidates:
        candidates = sorted(Path('.').glob('result_*.csv'))
    if not candidates:
        raise FileNotFoundError(f'プロット対象のCSVが見つかりません: {data_dir}')
    return candidates[-1]


def savgol_smooth_and_derivs(
    y: np.ndarray,
    dt: float,
    window_sec: float = 0.15,
    polyorder: int = 3,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """SciPy不要のSavitzky-Golayフィルタで平滑化・1階微分・2階微分を計算する。"""
    n = len(y)
    win = int(round(window_sec / dt))
    if win % 2 == 0:
        win += 1
    max_odd = n if n % 2 == 1 else n - 1
    win = max(polyorder + 2 + (polyorder % 2), min(win, max_odd))
    if win < polyorder + 2 or n < win:
        vel = np.gradient(y, dt)
        acc = np.gradient(vel, dt)
        return y.copy(), vel, acc

    half = win // 2
    x = np.arange(-half, half + 1, dtype=float)
    vandermonde = np.vander(x, polyorder + 1, increasing=True)
    pinv = np.linalg.pinv(vandermonde)
    padded = np.pad(y, pad_width=half, mode='edge')
    smooth = np.convolve(padded, pinv[0][::-1], mode='valid')
    vel = np.convolve(padded, pinv[1][::-1], mode='valid') / dt
    acc = 2.0 * np.convolve(padded, pinv[2][::-1], mode='valid') / (dt ** 2)
    return smooth, vel, acc


def compute_cross_correlation_lag(
    ref_sig: np.ndarray,
    resp_sig: np.ndarray,
    dt: float,
    max_lag_sec: float = 0.5,
) -> tuple[np.ndarray, np.ndarray, int, float, float]:
    """相互相関から最適時間遅れ（ms・ステップ数・最大相関係数）を推定する（配列長が異なる場合も対応）。"""
    n_ref = len(ref_sig)
    n_resp = len(resp_sig)
    max_lag_steps = max(1, int(round(max_lag_sec / dt)))
    lags = np.arange(-max_lag_steps, max_lag_steps + 1)
    corrs = []

    for lag in lags:
        r_start = max(0, -lag)
        r_end = min(n_ref, n_resp - lag)
        overlap = r_end - r_start

        if overlap < 5:
            corrs.append(0.0)
            continue

        s_start = r_start + lag
        r_seg = ref_sig[r_start:r_end]
        s_seg = resp_sig[s_start : s_start + overlap]

        if np.std(r_seg) < 1e-9 or np.std(s_seg) < 1e-9:
            corrs.append(0.0)
        else:
            corrs.append(float(np.corrcoef(r_seg, s_seg)[0, 1]))

    corrs_arr = np.asarray(corrs)
    best_idx = int(np.argmax(corrs_arr))
    best_lag_steps = int(lags[best_idx])
    return (
        lags * dt * 1000.0,
        corrs_arr,
        best_lag_steps,
        best_lag_steps * dt,
        float(corrs_arr[best_idx]),
    )


def shift_signal(sig: np.ndarray, lag_steps: int) -> np.ndarray:
    """指定ステップ数だけ信号を時間シフトする。"""
    if lag_steps > 0:
        return np.concatenate([np.full(lag_steps, sig[0]), sig[:-lag_steps]])
    if lag_steps < 0:
        return np.concatenate([sig[-lag_steps:], np.full(-lag_steps, sig[-1])])
    return sig.copy()


def prepare_comparison_data(
    csv_path: Path,
    sign_mode: str = 'auto',
) -> dict:
    """target_roll と phi_hum の比較用データを構築する。"""
    df = pd.read_csv(csv_path, comment='#')
    if 'time' not in df.columns or len(df) < 10:
        raise ValueError(f'有効な時系列データが含まれていません: {csv_path}')
    if not {'target_roll', 'phi_hum'}.issubset(df.columns):
        raise ValueError(f'CSVに target_roll と phi_hum 列が必要です: {csv_path.name}')

    time_arr = df['time'].to_numpy(dtype=float)
    dt_vals = np.diff(time_arr)
    valid_dt = dt_vals[dt_vals > 1e-6]
    dt = float(np.median(valid_dt)) if len(valid_dt) > 0 else 0.01

    raw_target = df['target_roll'].to_numpy(dtype=float)
    phi_hum = df['phi_hum'].to_numpy(dtype=float)

    # 符号判定（phi_hum の向きに target_roll を揃える）
    if sign_mode == 'invert':
        sign_factor = -1.0
    elif sign_mode == 'normal':
        sign_factor = 1.0
    else:
        corr_pos = np.corrcoef(raw_target, phi_hum)[0, 1] if np.std(raw_target) > 1e-9 else 0.0
        corr_neg = np.corrcoef(-raw_target, phi_hum)[0, 1] if np.std(raw_target) > 1e-9 else 0.0
        sign_factor = -1.0 if corr_neg > corr_pos else 1.0

    target_aligned = sign_factor * raw_target
    target_label = r'$-target\_roll$' if sign_factor < 0 else r'$target\_roll$'

    # 追従誤差・位相遅れ指標
    error_zero_lag = phi_hum - target_aligned
    rmse_zero_lag = float(np.sqrt(np.mean(error_zero_lag ** 2)))
    mae_zero_lag = float(np.mean(np.abs(error_zero_lag)))

    lag_ms_axis, corrs_arr, best_lag_steps, best_lag_sec, max_corr = compute_cross_correlation_lag(
        target_aligned, phi_hum, dt
    )
    shifted_target = shift_signal(target_aligned, best_lag_steps)
    error_lag_comp = phi_hum - shifted_target
    rmse_lag_comp = float(np.sqrt(np.mean(error_lag_comp ** 2)))

    if np.std(shifted_target) > 1e-9:
        slope, intercept = np.polyfit(shifted_target, phi_hum, 1)
        r_squared = float(np.corrcoef(shifted_target, phi_hum)[0, 1] ** 2)
    else:
        slope, intercept, r_squared = 0.0, 0.0, 0.0

    _, vel_target, _ = savgol_smooth_and_derivs(target_aligned, dt, window_sec=0.17)

    return {
        'csv_path': csv_path,
        'time': time_arr,
        'dt': dt,
        'sign_factor': sign_factor,
        'target': target_aligned,
        'target_label': target_label,
        'phi_hum': phi_hum,
        'shifted_target': shifted_target,
        'error_zero_lag': error_zero_lag,
        'error_lag_comp': error_lag_comp,
        'rmse_zero_lag': rmse_zero_lag,
        'mae_zero_lag': mae_zero_lag,
        'rmse_lag_comp': rmse_lag_comp,
        'lag_ms_axis': lag_ms_axis,
        'corrs_arr': corrs_arr,
        'best_lag_steps': best_lag_steps,
        'best_lag_sec': best_lag_sec,
        'max_corr': max_corr,
        'slope': float(slope),
        'intercept': float(intercept),
        'r_squared': r_squared,
        'vel_target': vel_target,
    }


def plot_pattern_timeseries(d: dict, out_path: Path):
    """パターン1: target_roll と phi_hum の時系列比較および追従誤差推移。"""
    t = d['time']
    target = d['target']
    phi_hum = d['phi_hum']

    fig, axs = plt.subplots(2, 1, figsize=(16, 8.5), sharex=True, gridspec_kw={'height_ratios': [1.2, 0.85]})

    # [上段] 1. target_roll vs phi_hum
    ax1 = axs[0]
    ax1.plot(t, target, color='black', linestyle='--', linewidth=1.8, label=f'Target Command ({d["target_label"]})')
    ax1.plot(t, phi_hum, color='#006699', linewidth=2.0, label=r'Measured Human Response ($\phi_{\mathrm{hum}}$)')
    ax1.fill_between(t, target, phi_hum, color='crimson', alpha=0.14, label='Tracking Error (phi_hum - target)')
    ax1.axhline(0.0, color='gray', linestyle=':', linewidth=0.9)
    ax1.set_title('1. Time-Series Comparison: Target Roll vs Measured phi_hum')
    ax1.set_ylabel('Normalized Angle [-1 to 1]')
    ax1.set_ylim(-1.15, 1.15)
    ax1.grid(True, linestyle=':', alpha=0.7)
    ax1.legend(loc='upper right', ncol=2)

    # [下段] 2. 追従誤差推移
    ax2 = axs[1]
    ax2.plot(t, d['error_zero_lag'], color='crimson', linewidth=1.4, label=f'Zero-lag Error (RMSE={d["rmse_zero_lag"]:.4f})')
    if d['best_lag_steps'] != 0:
        ax2.plot(t, d['error_lag_comp'], color='royalblue', linewidth=1.3, alpha=0.85,
                 label=f'Lag-comp Error (RMSE={d["rmse_lag_comp"]:.4f}, Lag={d["best_lag_sec"]*1000:.0f}ms)')
    ax2.axhline(0.0, color='black', linestyle='--', linewidth=1.0)
    ax2.set_title('2. Tracking Error (phi_hum - target_roll)')
    ax2.set_xlabel('Time [s]')
    ax2.set_ylabel('Tracking Error [norm]')
    ax2.grid(True, linestyle=':', alpha=0.7)
    ax2.legend(loc='upper right', ncol=2)

    fig.suptitle(f'[Time-Series Comparison] {d["csv_path"].name}', fontsize=13, fontweight='bold')
    plt.tight_layout()
    fig.savefig(out_path, dpi=300, bbox_inches='tight')
    plt.close(fig)


def plot_pattern_zoom(
    d: dict,
    out_path: Path,
    custom_range: tuple[float, float] | None = None,
) -> list[Path]:
    """パターン2: 動きの激しい区間を拡大し、3枚の個別画像として出力する。"""
    t = d['time']
    target = d['target']
    phi_hum = d['phi_hum']
    vel_t = d['vel_target']
    dt = d['dt']

    windows = []
    if custom_range is not None:
        t0, t1 = custom_range
        span = max((t1 - t0) / 3.0, 1.0)
        for i in range(3):
            s = t0 + i * span
            e = min(t0 + (i + 1) * span, t[-1])
            m = (t >= s) & (t <= e)
            if np.sum(m) >= 5:
                windows.append((s, e, m, f'Manual Window {i + 1}'))
    else:
        win_sec = min(6.0, max(2.0, (t[-1] - t[0]) / 5.0))
        win_steps = max(10, int(round(win_sec / dt)))
        stride = max(1, int(round(win_steps / 3.0)))
        scored = []
        for s_idx in range(0, len(t) - win_steps, stride):
            e_idx = s_idx + win_steps
            seg_t = target[s_idx:e_idx]
            seg_h = phi_hum[s_idx:e_idx]
            seg_v = vel_t[s_idx:e_idx]
            activity = float(np.std(seg_t) * np.mean(np.abs(seg_v)))
            err_rms = float(np.sqrt(np.mean((seg_h - seg_t) ** 2)))
            scored.append((activity * (0.4 + err_rms), t[s_idx], t[e_idx - 1]))
        scored.sort(key=lambda x: x[0], reverse=True)
        picked = []
        for _, s_t, e_t in scored:
            if all(abs(s_t - p[0]) >= win_sec * 0.85 for p in picked):
                picked.append((s_t, e_t))
            if len(picked) >= 3:
                break
        picked.sort(key=lambda x: x[0])
        for i, (s_t, e_t) in enumerate(picked):
            windows.append((s_t, e_t, (t >= s_t) & (t <= e_t), f'Active Window {i + 1}'))

    saved_paths: list[Path] = []

    for idx, (s_t, e_t, mask, label_prefix) in enumerate(windows):
        ts = t[mask]
        tg = target[mask]
        hm = phi_hum[mask]
        seg_rmse = float(np.sqrt(np.mean((hm - tg) ** 2)))
        _, _, _, seg_lag, seg_r = compute_cross_correlation_lag(tg, hm, dt, max_lag_sec=0.4)

        fig, ax = plt.subplots(figsize=(8.0, 4.8))
        ax.plot(ts, tg, color='black', linestyle='--', linewidth=1.9, label=d['target_label'])
        ax.plot(ts, hm, color='#006699', linewidth=2.2, label=r'$\phi_{\mathrm{hum}}$')
        ax.fill_between(ts, tg, hm, color='crimson', alpha=0.18)
        ax.axhline(0.0, color='gray', linestyle=':', linewidth=0.8)
        ax.set_title(
            f'{label_prefix}: [{s_t:.1f}s, {e_t:.1f}s]\n'
            f'RMSE={seg_rmse:.3f}, Lag={seg_lag*1000:.0f}ms, r={seg_r:.2f}'
        )
        ax.set_xlabel('Time [s]')
        ax.set_ylabel('Normalized Value')
        ax.set_xlim(s_t, e_t)
        ax.set_ylim(-1.15, 1.15)
        ax.grid(True, linestyle=':', alpha=0.7)
        ax.legend(loc='upper right', fontsize=9.5)

        plt.tight_layout()

        img_path = out_path.with_name(f'{out_path.stem}_{idx + 1}{out_path.suffix}')
        fig.savefig(img_path, dpi=300, bbox_inches='tight')
        plt.close(fig)
        saved_paths.append(img_path)

    return saved_paths


def plot_pattern_overview(d: dict, out_path: Path):
    """パターン3: 追従精度サマリ（散布図・位相遅れ相互相関・スライディング窓RMSE・累積誤差分布）。"""
    t = d['time']
    phi_hum = d['phi_hum']
    shifted_t = d['shifted_target']
    dt = d['dt']

    fig, axs = plt.subplots(2, 2, figsize=(16, 9))

    # [左上] 1. target_roll vs phi_hum 散布図（線形性・ゲイン）
    ax = axs[0, 0]
    sc = ax.scatter(shifted_t, phi_hum, c=t, cmap='viridis', s=10, alpha=0.45, label='Samples (Lag-aligned)')
    fig.colorbar(sc, ax=ax, label='Time [s]')
    gx = np.linspace(-1.05, 1.05, 100)
    ax.plot(gx, gx, 'k--', linewidth=1.5, label='Ideal 1:1 (y = x)')
    ax.plot(gx, d['slope'] * gx + d['intercept'], color='crimson', linewidth=1.8,
            label=f'Fit (slope={d["slope"]:.2f}, R²={d["r_squared"]:.2f})')
    ax.set_xlim(-1.05, 1.05)
    ax.set_ylim(-1.05, 1.05)
    ax.set_title('1. Target Roll vs phi_hum Linearity (Lag-aligned)')
    ax.set_xlabel(f'Lag-aligned {d["target_label"]} [norm]')
    ax.set_ylabel(r'Measured $\phi_{\mathrm{hum}}$ [norm]')
    ax.grid(True, linestyle=':', alpha=0.7)
    ax.legend(loc='upper left')

    # [右上] 2. 相互相関による時間遅れ診断
    ax = axs[0, 1]
    ax.plot(d['lag_ms_axis'], d['corrs_arr'], color='teal', linewidth=2.0, label='Cross-Correlation')
    ax.axvline(d['best_lag_sec'] * 1000.0, color='crimson', linestyle='--', linewidth=1.6,
               label=f'Peak Lag = {d["best_lag_sec"]*1000.0:.1f} ms (r={d["max_corr"]:.3f})')
    ax.axvline(0.0, color='gray', linestyle=':', linewidth=1.1)
    summary = (
        f'Zero-lag RMSE: {d["rmse_zero_lag"]:.4f}\n'
        f'Lag-comp RMSE: {d["rmse_lag_comp"]:.4f}\n'
        f'Est. Delay: {d["best_lag_sec"]*1000.0:.1f} ms\n'
        f'Gain Slope: {d["slope"]:.3f}'
    )
    ax.text(0.03, 0.95, summary, transform=ax.transAxes, va='top',
            bbox=dict(boxstyle='round', facecolor='white', alpha=0.9, edgecolor='gray'), fontsize=9.5)
    ax.set_title('2. Phase Delay Diagnosis (phi_hum vs target_roll)')
    ax.set_xlabel('Lag [ms] (Positive = phi_hum lags target_roll)')
    ax.set_ylabel('Correlation Coefficient')
    ax.set_ylim(-1.05, 1.05)
    ax.grid(True, linestyle=':', alpha=0.7)
    ax.legend(loc='lower right')

    # [左下] 3. スライディング窓 RMSE (2秒窓)
    ax = axs[1, 0]
    win_steps = max(10, int(round(2.0 / dt)))
    rolling_rmse = np.sqrt((pd.Series(d['error_zero_lag']) ** 2).rolling(win_steps, min_periods=5).mean()).to_numpy()
    ax.plot(t, rolling_rmse, color='crimson', linewidth=1.7, label='Rolling RMSE (2.0s window)')
    ax.set_title('3. Time-Varying Tracking RMSE (2.0s Sliding Window)')
    ax.set_xlabel('Time [s]')
    ax.set_ylabel('Rolling RMSE [norm]')
    ax.grid(True, linestyle=':', alpha=0.7)
    ax.legend(loc='upper right')

    # [右下] 4. 絶対誤差の累積分布 (CDF)
    ax = axs[1, 1]
    err_z = np.sort(np.abs(d['error_zero_lag']))
    err_l = np.sort(np.abs(d['error_lag_comp']))
    cdf = np.arange(1, len(err_z) + 1) / len(err_z) * 100.0
    ax.plot(err_z, cdf, color='crimson', linewidth=2.0, label='Zero-lag |phi_hum - target_roll|')
    if d['best_lag_steps'] != 0:
        ax.plot(err_l, cdf, color='royalblue', linestyle='--', linewidth=2.0, label='Lag-compensated |Error|')
    for th in (0.1, 0.25, 0.5):
        pct = float(np.mean(err_z <= th) * 100.0)
        ax.axvline(th, color='gray', linestyle=':', linewidth=1.0)
        ax.text(th + 0.01, max(pct - 5, 5), f'≤{th}: {pct:.1f}%', fontsize=8.5)
    ax.set_title('4. Cumulative Distribution of Tracking Error (CDF)')
    ax.set_xlabel('Absolute Error [norm]')
    ax.set_ylabel('Cumulative Percentage [%]')
    ax.set_ylim(0, 102)
    ax.grid(True, linestyle=':', alpha=0.7)
    ax.legend(loc='lower right')

    fig.suptitle(f'[Tracking Summary] Overview Metrics: {d["csv_path"].name}', fontsize=13, fontweight='bold')
    plt.tight_layout()
    fig.savefig(out_path, dpi=300, bbox_inches='tight')
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(
        description='target_roll と phi_hum の追従性を比較可視化します'
    )
    parser.add_argument('--csv', type=Path, default=None, help='評価対象の result_*.csv パス')
    parser.add_argument('--pattern', nargs='+', choices=['all', *ALL_PATTERNS, 'three_way'], default=None,
                        help='生成するグラフパターン (all / timeseries / zoom / overview)')
    parser.add_argument('--zoom-range', nargs=2, type=float, metavar=('START_SEC', 'END_SEC'), default=None,
                        help='zoomパターンで手動拡大する時間範囲 [s]（例: --zoom-range 35 45）')
    parser.add_argument('--sign', choices=['auto', 'invert', 'normal'], default='auto',
                        help='target_roll の符号整合モード')
    args = parser.parse_args()

    try:
        workspace_dir = Path(__file__).resolve().parents[3]
    except IndexError:
        workspace_dir = Path('.')

    csv_path = resolve_csv_path(workspace_dir, args.csv if args.csv is not None else TARGET_CSV)
    if not csv_path.is_file():
        raise FileNotFoundError(f'指定されたCSVファイルが存在しません: {csv_path}')

    d = prepare_comparison_data(csv_path, sign_mode=args.sign)

    raw_patterns = args.pattern if args.pattern is not None else PLOT_PATTERNS
    if isinstance(raw_patterns, str):
        raw_patterns = [raw_patterns]
    normalized = ['timeseries' if p == 'three_way' else p for p in raw_patterns]
    patterns = list(ALL_PATTERNS) if 'all' in normalized else list(dict.fromkeys(normalized))

    print('====================================================')
    print('追従性評価: target_roll vs phi_hum')
    print(f'メインCSV          : {csv_path.name}')
    print('====================================================')
    print(f'符号整合           : {"反転 (-target_roll)" if d["sign_factor"] < 0 else "正転 (+target_roll)"}')
    print(f'ゼロラグ追従 RMSE  : {d["rmse_zero_lag"]:.4f} [norm]')
    print(f'推定応答遅れ (Lag) : {d["best_lag_sec"] * 1000.0:.1f} ms ({d["best_lag_steps"]} steps)')
    print(f'遅れ補正後 RMSE    : {d["rmse_lag_comp"]:.4f} [norm]')
    print(f'追従ゲイン比 (傾き): {d["slope"]:.4f} (R^2 = {d["r_squared"]:.4f})')
    print('====================================================')

    plt.rcParams.update({
        'font.size': 11,
        'axes.titlesize': 12,
        'axes.labelsize': 11,
        'xtick.labelsize': 10,
        'ytick.labelsize': 10,
        'legend.fontsize': 9.5,
    })

    out_dir = csv_path.parent / f'tracking_eval_{csv_path.stem}'
    out_dir.mkdir(parents=True, exist_ok=True)
    custom_range = tuple(args.zoom_range) if args.zoom_range is not None else None

    for pat in patterns:
        if pat == 'timeseries':
            p = out_dir / '1_timeseries.png'
            plot_pattern_timeseries(d, p)
            print(f'保存完了: {p}')
        elif pat == 'zoom':
            zoom_paths = plot_pattern_zoom(d, out_dir / '2_zoom.png', custom_range=custom_range)
            for p in zoom_paths:
                print(f'保存完了: {p}')
        elif pat == 'overview':
            p = out_dir / '3_tracking_overview.png'
            plot_pattern_overview(d, p)
            print(f'保存完了: {p}')

    print(f'\nすべての比較グラフを保存しました: {out_dir}')


if __name__ == '__main__':
    main()