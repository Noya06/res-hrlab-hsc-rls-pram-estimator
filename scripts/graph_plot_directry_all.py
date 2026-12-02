#!/usr/bin/env python3
"""指定ディレクトリ内のCSVをポスター用の形式で一括プロットする。"""

import argparse
from pathlib import Path
import sys

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

# Unityの指定パラメータ設定 (SplinePathGenerator.cs と同じ計算式)
START_Z = -1.0
MAIN_AMPLITUDE = 1.0
MAIN_WAVELENGTH = 20.0
SUB_AMPLITUDE = 1.0
SUB_WAVELENGTH = 10.0

K1 = 2.0 * np.pi / MAIN_WAVELENGTH
K2 = 2.0 * np.pi / SUB_WAVELENGTH


def calc_path_y_and_angle(x_val):
    dz = x_val - START_Z
    y_p = MAIN_AMPLITUDE * np.sin(dz * K1) + SUB_AMPLITUDE * np.sin(dz * K2)
    dy_dx = (
        MAIN_AMPLITUDE * K1 * np.cos(dz * K1)
        + SUB_AMPLITUDE * K2 * np.cos(dz * K2)
    )
    return y_p, np.arctan(dy_dx)


PARAM_LABEL_MAP = {
    'rls_theta_0': r'$\hat{\theta}_0$ ($e_2$)',
    'rls_theta_1': r'$\hat{\theta}_1$ ($e_3$)',
    'rls_theta_2': r'$\hat{\theta}_2$ ($e_2|e_2|$)',
    'rls_theta_3': r'$\hat{\theta}_3$ ($e_3|e_3|$)',
    'rls_theta_4': r'$\hat{\theta}_4$ ($e_2|e_3|$)',
    'rls_theta_5': r'$\hat{\theta}_5$ ($|e_2|e_3$)',
    'rls_theta_6': r'$\hat{\theta}_6$ (bias 1.0)',
    'rls_theta_7': r'$\hat{\theta}_7$ ($\rho$)',
    'rls_theta_8': r'$\hat{\theta}_8$ ($e_2(t-L)$)',
    'rls_theta_9': r'$\hat{\theta}_9$ ($e_3(t-L)$)',
    'rls_theta_e2': r'$\hat{\theta}_{e_2}$ ($e_2$)',
    'rls_theta_e3': r'$\hat{\theta}_{e_3}$ ($e_3$)',
    'rls_theta_e2_abs_e2': r'$\hat{\theta}_{e_2|e_2|}$ ($e_2|e_2|$)',
    'rls_theta_e3_abs_e3': r'$\hat{\theta}_{e_3|e_3|}$ ($e_3|e_3|$)',
    'rls_theta_e2_abs_e3': r'$\hat{\theta}_{e_2|e_3|}$ ($e_2|e_3|$)',
    'rls_theta_abs_e2_e3': r'$\hat{\theta}_{|e_2|e_3}$ ($|e_2|e_3$)',
    'rls_theta_bias': r'$\hat{\theta}_{\mathrm{bias}}$ (bias 1.0)',
    'rls_theta_rho': r'$\hat{\theta}_{\rho}$ ($\rho$)',
    'rls_theta_e2_delay': r'$\hat{\theta}_{e_2(t-L)}$ ($e_2(t-L)$)',
    'rls_theta_e3_delay': r'$\hat{\theta}_{e_3(t-L)}$ ($e_3(t-L)$)',
}


def calc_trajectory_from_csv(csv_path: Path):
    """CSVから運動学に基づく機体位置を算出する。"""
    df_item = pd.read_csv(csv_path, comment='#')
    dt_item = np.diff(df_item['time']).mean()
    time_elapsed = df_item['time'] - df_item['time'].iloc[0]
    mask = time_elapsed <= 100.0

    x_arr = np.zeros(len(df_item))
    y_arr = np.zeros(len(df_item))
    y_init, _ = calc_path_y_and_angle(x_arr[0])
    y_arr[0] = y_init + (
        df_item.loc[0, 'e_2'] if 'e_2' in df_item.columns else 0.0
    )

    for i in range(1, len(df_item)):
        v_xi = df_item.loc[i, 'v_xi'] if 'v_xi' in df_item.columns else 0.0
        e3 = df_item.loc[i, 'e_3'] if 'e_3' in df_item.columns else 0.0
        _, theta_path = calc_path_y_and_angle(x_arr[i - 1])
        psi = theta_path + e3
        x_arr[i] = x_arr[i - 1] + v_xi * np.cos(psi) * dt_item
        y_arr[i] = y_arr[i - 1] + v_xi * np.sin(psi) * dt_item

    return x_arr[mask], y_arr[mask]


def get_path_label_and_color(stem: str) -> tuple[str, str]:
    """CSVファイル名から凡例ラベルと色を取得する。"""
    if 'no_result' in stem:
        return 'Base Controller', 'black'
    if 'tuned' in stem:
        return 'Tuned Controller', '#009B9F'
    if 'hum' in stem:
        return 'Human', '#006699'
    return stem, 'purple'


def plot_single_csv(csv_path: Path, csv_files: list[Path], show: bool = False) -> bool:
    """CSVごとにポスター用の4種類のグラフを2つの比率で保存する。"""
    try:
        df = pd.read_csv(csv_path, comment='#')
    except Exception as e:
        print(f"[Error] CSV読み込み失敗: {csv_path.name} ({e})")
        return False

    if 'time' not in df.columns or len(df) < 2:
        print(f"[Skip] 有効なデータ行または time 列がありません: {csv_path.name}")
        return False

    dt = np.diff(df['time']).mean()
    x = np.zeros(len(df))
    y = np.zeros(len(df))
    y_init, _ = calc_path_y_and_angle(x[0])
    y[0] = y_init + (df.loc[0, 'e_2'] if 'e_2' in df.columns else 0.0)

    for i in range(1, len(df)):
        v_xi = df.loc[i, 'v_xi'] if 'v_xi' in df.columns else 0.0
        e3 = df.loc[i, 'e_3'] if 'e_3' in df.columns else 0.0
        _, theta_path = calc_path_y_and_angle(x[i - 1])
        psi = theta_path + e3
        x[i] = x[i - 1] + v_xi * np.cos(psi) * dt
        y[i] = y[i - 1] + v_xi * np.sin(psi) * dt

    y_path, _ = calc_path_y_and_angle(x)

    plt.rcParams.update({
        'font.size': 28,
        'axes.labelsize': 34,
        'xtick.labelsize': 28,
        'ytick.labelsize': 28,
        'legend.fontsize': 26,
    })

    def plot_trajectory(ax):
        mask_50s = (df['time'] - df['time'].iloc[0]) <= 50.0
        label, color = get_path_label_and_color(csv_path.stem)
        ax.plot(
            x[mask_50s], y_path[mask_50s], label='Reference Path',
            color='gray', linestyle='--', linewidth=3.5, zorder=1,
        )
        ax.plot(
            x[mask_50s], y[mask_50s], label=label,
            color=color, linewidth=3.5, zorder=2,
        )
        ax.set_xlabel('x [m]')
        ax.set_ylabel('y [m]')
        ax.grid(True, linestyle=':', alpha=0.7)
        ax.legend(fontsize=26)
        ax.axis('equal')

    def plot_combined_trajectory(ax):
        ref_plotted = False
        for i, csv_file in enumerate(csv_files):
            try:
                x_item, y_item = calc_trajectory_from_csv(csv_file)
                if len(x_item) == 0:
                    continue

                if not ref_plotted:
                    y_ref, _ = calc_path_y_and_angle(x_item)
                    ax.plot(
                        x_item, y_ref, label='Reference Path', color='gray',
                        linestyle='--', linewidth=3.5, zorder=1,
                    )
                    ref_plotted = True

                label, color = get_path_label_and_color(csv_file.stem)
                ax.plot(
                    x_item, y_item, label=label, color=color, linewidth=3.5,
                    alpha=0.85, zorder=2 + i,
                )
            except Exception as e:
                print(f"[Warning] 合成プロット失敗 ({csv_file.name}): {e}")

        ax.set_xlabel('x [m]')
        ax.set_ylabel('y [m]')
        ax.grid(True, linestyle=':', alpha=0.7)
        ax.legend(fontsize=24, loc='best')
        ax.axis('equal')

    def plot_rmse(ax):
        has_rmse = 'rls_rmse' in df.columns
        has_innovation = 'rls_innovation' in df.columns

        if has_rmse or has_innovation:
            if has_rmse:
                rmse_series = df['rls_rmse'].copy()
            else:
                cumsum = (df['rls_innovation'] ** 2).cumsum()
                count = np.arange(1, len(df) + 1)
                rmse_series = np.sqrt(cumsum / count)

            theta_columns = [
                col for col in df.columns if col.startswith('rls_theta_')
            ]
            if theta_columns:
                diff = df[theta_columns].diff().abs().sum(axis=1)
                changes = diff > 1e-9
                if changes.any():
                    last_update_idx = changes[changes].index[-1]
                    rmse_series.iloc[last_update_idx:] = rmse_series.iloc[
                        last_update_idx
                    ]

            ax.plot(
                df['time'], rmse_series, color='blue', linewidth=3.5,
                label=r'Cumulative RMSE ($\sqrt{\frac{1}{N}\sum (y-\xi^T\theta)^2}$)',
            )
            ax.set_xlabel('Time [s]')
            ax.set_ylabel('RMSE [rad]')
            ax.set_xlim(0, 60)
            ax.set_ylim(0, 1)
            ax.grid(True, linestyle=':', alpha=0.7)
            ax.legend(fontsize=24)
        else:
            ax.text(
                0.5, 0.5, 'RLS error columns are not available in this CSV',
                ha='center', va='center', fontsize=24,
            )
            ax.set_axis_off()

    def plot_parameters(ax):
        theta_columns = [
            col for col in df.columns if col.startswith('rls_theta_')
        ]
        if theta_columns:
            for col in theta_columns:
                ax.plot(
                    df['time'], df[col],
                    label=PARAM_LABEL_MAP.get(col, col), linewidth=2.8,
                )
            ax.set_xlabel('Time [s]')
            ax.set_ylabel(r'$\hat{\theta}$')
            ax.set_xlim(0, 60)
            ax.grid(True, linestyle=':', alpha=0.7)
            ax.legend(loc='upper right', ncol=2, fontsize=21)
        else:
            ax.text(
                0.5, 0.5, 'RLS parameter columns are not available in this CSV',
                ha='center', va='center', fontsize=24,
            )
            ax.set_axis_off()

    aspect_ratios = {
        '4x3': (12, 9),
        '16x9': (16, 9),
    }
    graphs = [
        ('trajectory', plot_trajectory),
        ('combined_trajectory', plot_combined_trajectory),
        ('rmse', plot_rmse),
        ('parameters', plot_parameters),
    ]

    output_dir = csv_path.parent / f"plots_{csv_path.stem}"
    output_dir.mkdir(parents=True, exist_ok=True)
    figures = []
    for graph_name, plot_func in graphs:
        for ratio_name, figsize in aspect_ratios.items():
            fig, ax = plt.subplots(figsize=figsize)
            plot_func(ax)
            plt.tight_layout()
            save_path = output_dir / f"{graph_name}_{ratio_name}.png"
            fig.savefig(save_path, dpi=300, bbox_inches='tight')
            print(f"保存完了: {save_path}")
            figures.append(fig)

    if show:
        plt.show()
    for fig in figures:
        plt.close(fig)

    print(f"\nすべての画像をディレクトリに保存しました: {output_dir}")
    return True


def main():
    parser = argparse.ArgumentParser(
        description="指定ディレクトリ内のCSVをポスター用形式でグラフ化します"
    )
    workspace_dir = Path(__file__).resolve().parents[3]
    default_dir = workspace_dir / 'data' / 'datafiles'

    parser.add_argument(
        '--dir',
        type=Path,
        default=default_dir,
        help=f"対象ディレクトリ (デフォルト: {default_dir})",
    )
    parser.add_argument(
        '--show',
        action='store_true',
        help="グラフ生成時にウィンドウ表示も行うか",
    )

    args = parser.parse_args()
    target_dir = args.dir

    if not target_dir.exists() or not target_dir.is_dir():
        print(f"[Error] 指定されたディレクトリが存在しません: {target_dir}")
        sys.exit(1)

    csv_files = sorted(target_dir.glob('*.csv'))
    if not csv_files:
        print(f"[Info] 対象ディレクトリ内にCSVファイルが見つかりませんでした: {target_dir}")
        return

    print(f"=== 合計 {len(csv_files)} 件のCSVファイルを処理します ===")
    print(f"ディレクトリ: {target_dir}")

    success_count = 0
    for idx, csv_path in enumerate(csv_files, start=1):
        print(f"\n[{idx}/{len(csv_files)}] 処理中: {csv_path.name}")
        if plot_single_csv(csv_path, csv_files, show=args.show):
            success_count += 1

    print("\n" + "=" * 50)
    print(f"=== 完了: {success_count} / {len(csv_files)} 件のCSVについて各8枚の画像を生成しました ===")
    print("=" * 50)


if __name__ == '__main__':
    main()
