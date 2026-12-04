from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# ---------------------------------------------------------
# 1. データ読み込みと出力ディレクトリの作成
# ---------------------------------------------------------
workspace_dir = Path(__file__).resolve().parents[3]
# 比較するCSVをここに列挙する。相対パスはworkspace/dataからの相対。
# 先頭のCSVを単体グラフと出力先の基準にする。空リストなら同じフォルダ内を比較。
CSV_FILES = [
    Path('datafiles/no_result_20261202_233945_steps10000.csv'),
    Path('datafiles/inside_6_hum_result_20261203_142217_steps10000.csv'),
    Path('datafiles/inside_6_comjoy_result_20261203_142459_steps10000.csv'),
    Path('datafiles/inside_6_comjoy_0.5_result_20261203_143444_steps10000.csv'),
]

if CSV_FILES:
    csv_files = [
        path if path.is_absolute() else workspace_dir / 'data' / path
        for path in CSV_FILES
    ]
    missing_files = [path for path in csv_files if not path.is_file()]
    if missing_files:
        raise FileNotFoundError(
            '指定されたCSVファイルがありません: '
            + ', '.join(str(path) for path in missing_files)
        )
    filename = csv_files[0]
else:
    filename = workspace_dir / 'data' / 'result_20261202_201242_steps10000.csv'
    if not filename.exists():
        candidates = sorted((workspace_dir / 'data').glob('*.csv'))
        if not candidates:
            raise FileNotFoundError(f'プロット対象のCSVがありません: {filename.parent}')
        filename = candidates[-1]
    csv_files = sorted(filename.parent.glob('*.csv'))

df = pd.read_csv(filename, comment='#')

# 保存先ディレクトリ（CSVファイル名に基づいたフォルダを自動作成）
output_dir = filename.parent / f"plots_{filename.stem}"
output_dir.mkdir(parents=True, exist_ok=True)

# ---------------------------------------------------------
# 2. CSVに記録されたUnityの位置
# ---------------------------------------------------------
position_columns = {'position_x', 'position_z'}
missing_position_columns = position_columns.difference(df.columns)
if missing_position_columns:
    missing = ', '.join(sorted(missing_position_columns))
    raise ValueError(f"走行位置を描画するための列がありません: {missing}")

elapsed = df['time'] - df['time'].iloc[0]
trajectory_mask = elapsed <= 50.0
x = df.loc[trajectory_mask, 'position_z'].to_numpy(dtype=float)
y = df.loc[trajectory_mask, 'position_x'].to_numpy(dtype=float)

# ---------------------------------------------------------
# 3. グラフ描画用の共通設定・関数定義（ポスター用：文字と凡例をさらに拡大）
# ---------------------------------------------------------
plt.rcParams.update({
    'font.size': 28,
    'axes.labelsize': 34,
    'xtick.labelsize': 28,
    'ytick.labelsize': 28,
    'legend.fontsize': 26,
})

param_label_map = {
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
    """CSVから記録済みのUnity位置 (x, z) を抽出する。"""
    df_item = pd.read_csv(csv_path, comment='#')
    required_columns = {'time', 'position_x', 'position_z'}
    missing_columns = required_columns.difference(df_item.columns)
    if missing_columns:
        missing = ', '.join(sorted(missing_columns))
        raise ValueError(f"必要な走行位置列がありません: {missing}")

    elapsed = df_item['time'] - df_item['time'].iloc[0]
    mask = elapsed <= 100.0
    return (
        df_item.loc[mask, 'position_z'].to_numpy(dtype=float),
        df_item.loc[mask, 'position_x'].to_numpy(dtype=float),
    )

def get_path_label_and_color(stem: str) -> tuple[str, str]:
    """CSVファイル名から凡例ラベルと色を取得"""
    if 'no_result' in stem:
        return 'Base Controller', 'black'
    elif 'tuned' in stem:
        return 'Tuned Controller', '#009B9F'
    elif 'hum' in stem:
        return 'Human', '#006699'
    return stem, 'purple'

def plot_trajectory(ax):
    """1. 走行経路 (はじめの50s分)"""
    label, color = get_path_label_and_color(filename.stem)
    ax.plot(x, y, label=label, color=color, linewidth=3.5, zorder=2)

    # グラフタイトルはなし
    ax.set_xlabel('z [m]')
    ax.set_ylabel('x [m]')
    ax.xaxis.label.set_size(17)
    ax.yaxis.label.set_size(17)
    ax.tick_params(labelsize=14)
    ax.set_xlim(0, 50)
    ax.set_ylim(-10, 10)
    ax.set_aspect(1, adjustable='box')
    ax.grid(True, linestyle=':', alpha=0.7)
    ax.legend(fontsize=13)

def plot_combined_trajectory(ax):
    """2. 指定されたCSVの走行経路を合成プロットする。"""
    for i, csv_file in enumerate(csv_files):
        try:
            x_item, y_item = calc_trajectory_from_csv(csv_file)
            if len(x_item) == 0:
                continue

            label, color = get_path_label_and_color(csv_file.stem)
            ax.plot(x_item, y_item, label=label, color=color, linewidth=3.5, alpha=0.85, zorder=2 + i)
        except Exception as e:
            print(f"[Warning] 合成プロット失敗 ({csv_file.name}): {e}")

    # グラフタイトルはなし
    ax.set_xlabel('z [m]')
    ax.set_ylabel('x [m]')
    ax.xaxis.label.set_size(17)
    ax.yaxis.label.set_size(17)
    ax.tick_params(labelsize=14)
    ax.set_xlim(0, 50)
    ax.set_ylim(-10, 10)
    ax.set_aspect(1, adjustable='box')
    ax.grid(True, linestyle=':', alpha=0.7)
    ax.legend(fontsize=10, loc='best')

def plot_rmse(ax):
    """3. 予測誤差の累積RMSE"""
    has_rmse = 'rls_rmse' in df.columns
    has_innovation = 'rls_innovation' in df.columns

    if has_rmse or has_innovation:
        if has_rmse:
            rmse_series = df['rls_rmse'].copy()
        else:
            cumsum = (df['rls_innovation'] ** 2).cumsum()
            count = np.arange(1, len(df) + 1)
            rmse_series = np.sqrt(cumsum / count)

        # パラメータが固定化された以降はRMSEも固定値として保持
        theta_columns = [col for col in df.columns if col.startswith('rls_theta_')]
        if theta_columns:
            diff = df[theta_columns].diff().abs().sum(axis=1)
            changes = diff > 1e-9
            if changes.any():
                last_update_idx = changes[changes].index[-1]
                rmse_series.iloc[last_update_idx:] = rmse_series.iloc[last_update_idx]

        ax.plot(
            df['time'], rmse_series, color='blue', linewidth=3.5,
            label=r'Cumulative RMSE ($\sqrt{\frac{1}{N}\sum (y-\xi^T\theta)^2}$)'
        )
        # グラフタイトルはなし
        ax.set_xlabel('Time [s]')
        ax.set_ylabel('RMSE [rad]')
        ax.set_xlim(0, 60)
        ax.set_ylim(0, 1)
        ax.grid(True, linestyle=':', alpha=0.7)
        ax.legend(fontsize=24)
    else:
        ax.text(
            0.5, 0.5, 'RLS error columns are not available in this CSV',
            ha='center', va='center', fontsize=24
        )
        ax.set_axis_off()

def plot_parameters(ax):
    """4. RLS各パラメータの推移"""
    theta_columns = [col for col in df.columns if col.startswith('rls_theta_')]
    if theta_columns:
        for col in theta_columns:
            display_label = param_label_map.get(col, col)
            ax.plot(df['time'], df[col], label=display_label, linewidth=2.8)
        # グラフタイトルはなし
        ax.set_xlabel('Time [s]')
        ax.set_ylabel(r'$\hat{\theta}$')
        ax.set_xlim(0, 60)
        ax.grid(True, linestyle=':', alpha=0.7)
        ax.legend(loc='upper right', ncol=2, fontsize=21)
    else:
        ax.text(
            0.5, 0.5, 'RLS parameter columns are not available in this CSV',
            ha='center', va='center', fontsize=24
        )
        ax.set_axis_off()

# ---------------------------------------------------------
# 4. 4:3 と 16:9 の画像を生成してディレクトリに一括保存
# ---------------------------------------------------------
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

for graph_name, plot_func in graphs:
    for ratio_name, figsize in aspect_ratios.items():
        fig, ax = plt.subplots(figsize=figsize)
        plot_func(ax)
        plt.tight_layout()

        save_path = output_dir / f"{graph_name}_{ratio_name}.png"
        fig.savefig(save_path, dpi=300, bbox_inches='tight')
        plt.close(fig)  # メモリ解放のためクローズ
        print(f"保存完了: {save_path}")

print(f"\nすべての画像をディレクトリに保存しました: {output_dir}")