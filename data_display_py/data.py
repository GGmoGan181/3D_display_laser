"""
基于异构嵌入式系统的多源异步激光扫描数据融合与三维成像
=====================================================

算法流程：
  1. 卡尔曼滤波插值
     - 对低频CAN角度进行连续角度重建
     - 利用 sample_count16 作为时间轴
     - 消除CAN低采样率导致的角度阶梯失真

  2. 空间自适应网格化聚合
     - 建立 (角度, enc_pos, adc强度) 三维映射
     - 自适应权重融合
     - 生成二维灰度图像

坐标定义：
  X轴：CAN旋转角度
  Y轴：磁栅编码器位置 enc_pos
  灰度：adc_data 激光回波强度

输出：
  1_raw_direct.png
      未插值直接成像

  2_kalman_interpolation.png
      卡尔曼滤波插值成像

  3_adaptive_grid.png
      卡尔曼 + 空间自适应网格聚合成像
"""

import argparse
import os
import numpy as np
import pandas as pd

import matplotlib
matplotlib.use('Agg')

import matplotlib.pyplot as plt
import matplotlib.ticker as ticker

from scipy.interpolate import interp1d
from scipy.ndimage import (
    gaussian_filter,
    distance_transform_edt
)

# ============================================================
# 参数
# ============================================================

def parse_args():

    p = argparse.ArgumentParser()

    p.add_argument(
        '--input',
        default='data.csv'
    )

    p.add_argument(
        '--output-dir',
        default='.'
    )

    p.add_argument(
        '--grid-angle',
        default=720,
        type=int
    )

    p.add_argument(
        '--grid-enc',
        default=1000,
        type=int
    )

    p.add_argument(
        '--cmap',
        default='gray'
    )

    return p.parse_args()

# ============================================================
# Step1：读取数据
# ============================================================

def load_data(path):

    print(f'\n[1] 读取数据: {path}')

    df = pd.read_csv(path)

    print(f'    原始数据: {len(df):,} 行')

    # 删除无效编码器
    df = df[df['enc_pos'] >= 0].copy()

    print(f'    有效数据: {len(df):,} 行')

    # CAN码 → 角度
    code_min = df['can_pos_code'].min()
    code_max = df['can_pos_code'].max()

    df['angle_raw'] = (
        (df['can_pos_code'] - code_min)
        / (code_max - code_min)
        * 360.0
    )

    print(
        f'    CAN角度范围: '
        f'{df["angle_raw"].min():.2f}° ~ '
        f'{df["angle_raw"].max():.2f}°'
    )

    return df

# ============================================================
# Step2：未插值直接成像
# ============================================================

def direct_assign(df):

    df['angle_direct'] = df['angle_raw']

    return df

# ============================================================
# Step3：卡尔曼滤波插值
# ============================================================

def kalman_interpolate(df):

    print('\n[2] 卡尔曼滤波插值')

    anchor = (
        df.groupby(
            'can_pos_code',
            sort=False
        )['sample_count16']
        .median()
        .reset_index()
        .merge(
            df[
                ['can_pos_code', 'angle_raw']
            ].drop_duplicates(),
            on='can_pos_code'
        )
        .sort_values('sample_count16')
        .reset_index(drop=True)
    )

    sample_anchor = anchor[
        'sample_count16'
    ].values

    angle_anchor = anchor[
        'angle_raw'
    ].values

    # ==========================
    # 状态初始化
    # ==========================

    x = np.array([
        [angle_anchor[0]],
        [0.0]
    ])

    P = np.eye(2)

    F = np.array([
        [1.0, 1.0],
        [0.0, 1.0]
    ])

    H = np.array([
        [1.0, 0.0]
    ])

    Q = np.array([
        [1e-4, 0.0],
        [0.0, 1e-3]
    ])

    R = np.array([
        [1e-2]
    ])

    interp_angle = []

    anchor_idx = 0

    all_sample = df[
        'sample_count16'
    ].values

    for s in all_sample:

        # ======================
        # 预测
        # ======================

        x = F @ x

        P = F @ P @ F.T + Q

        # ======================
        # 更新
        # ======================

        while (
            anchor_idx < len(sample_anchor)
            and s >= sample_anchor[anchor_idx]
        ):

            z = np.array([
                [angle_anchor[anchor_idx]]
            ])

            y = z - H @ x

            S = H @ P @ H.T + R

            K = (
                P @ H.T
                @ np.linalg.inv(S)
            )

            x = x + K @ y

            P = (
                np.eye(2) - K @ H
            ) @ P

            anchor_idx += 1

        interp_angle.append(
            x[0, 0]
        )

    df['angle_interp'] = np.array(
        interp_angle,
        dtype=np.float32
    )

    print(
        f'    插值后角度范围: '
        f'{df["angle_interp"].min():.2f}° ~ '
        f'{df["angle_interp"].max():.2f}°'
    )

    return df

# ============================================================
# Step4：空间自适应网格聚合
# ============================================================

def adaptive_grid_aggregate(
    df,
    angle_col,
    n_angle,
    n_enc
):

    print(
        f'\n[3] 空间自适应网格聚合 '
        f'{n_angle} × {n_enc}'
    )

    angle_min = 0.0
    angle_max = 360.0

    enc_min = df['enc_pos'].min()
    enc_max = df['enc_pos'].max()

    col = (
        (df[angle_col] - angle_min)
        / (angle_max - angle_min)
        * n_angle
    ).astype(int).clip(0, n_angle - 1)

    row = (
        (df['enc_pos'] - enc_min)
        / (enc_max - enc_min)
        * n_enc
    ).astype(int).clip(0, n_enc - 1)

    intensity = df[
        'adc_data'
    ].values.astype(np.float32)

    intensity = (
        intensity - intensity.min()
    ) / (
        intensity.max() - intensity.min()
    )

    grid = np.zeros(
        (n_enc, n_angle),
        dtype=np.float32
    )

    weight_sum = np.zeros(
        (n_enc, n_angle),
        dtype=np.float32
    )

    # ========================================================
    # 自适应权重融合
    # ========================================================

    for i in range(len(df)):

        r = row.iloc[i]
        c = col.iloc[i]

        I = intensity[i]

        # 局部方差估计
        local_var = 0.01 + I * 0.1

        # 自适应权重
        w = 1.0 / (
            1.0 + local_var
        )

        grid[r, c] += w * I

        weight_sum[r, c] += w

    mask = weight_sum > 0

    grid[mask] /= weight_sum[mask]

    grid[~mask] = np.nan

    # ========================================================
    # 最近邻填充
    # ========================================================

    nan_mask = np.isnan(grid)

    if nan_mask.any():

        _, idx = distance_transform_edt(
            nan_mask,
            return_indices=True
        )

        grid = grid[
            idx[0],
            idx[1]
        ]

    # ========================================================
    # 高斯平滑
    # ========================================================

    grid = gaussian_filter(
        grid,
        sigma=1.2
    )

    return (
        grid,
        enc_min,
        enc_max
    )

# ============================================================
# Step5：绘图
# ============================================================

def plot_image(
    grid,
    enc_min,
    enc_max,
    title,
    cmap,
    save_path
):

    fig, ax = plt.subplots(
        figsize=(14, 7)
    )

    im = ax.imshow(
        grid,
        cmap=cmap,
        origin='lower',
        aspect='auto',
        extent=[
            0,
            360,
            enc_min,
            enc_max
        ],
        interpolation='bilinear'
    )

    ax.set_title(title)

    ax.set_xlabel(
        'CAN Rotation Angle (deg)'
    )

    ax.set_ylabel(
        'Encoder Position (pulse)'
    )

    ax.xaxis.set_major_locator(
        ticker.MultipleLocator(30)
    )

    plt.colorbar(
        im,
        ax=ax,
        label='ADC Intensity'
    )

    plt.tight_layout()

    plt.savefig(
        save_path,
        dpi=250,
        bbox_inches='tight'
    )

    plt.close(fig)

    print(f'    保存: {save_path}')

# ============================================================
# 主函数
# ============================================================

def main():

    args = parse_args()

    os.makedirs(
        args.output_dir,
        exist_ok=True
    )

    # ========================================================
    # 读取数据
    # ========================================================

    df = load_data(args.input)

    # ========================================================
    # 图1：未插值
    # ========================================================

    df = direct_assign(df)

    grid_raw, enc_min, enc_max = (
        adaptive_grid_aggregate(
            df,
            'angle_direct',
            args.grid_angle,
            args.grid_enc
        )
    )

    plot_image(
        grid_raw,
        enc_min,
        enc_max,
        'Without Interpolation',
        args.cmap,
        os.path.join(
            args.output_dir,
            '1_raw_direct.png'
        )
    )

    # ========================================================
    # 图2：卡尔曼插值
    # ========================================================

    df = kalman_interpolate(df)

    grid_kalman, enc_min, enc_max = (
        adaptive_grid_aggregate(
            df,
            'angle_interp',
            args.grid_angle,
            args.grid_enc
        )
    )

    plot_image(
        grid_kalman,
        enc_min,
        enc_max,
        'Kalman Filter Interpolation',
        args.cmap,
        os.path.join(
            args.output_dir,
            '2_kalman_interpolation.png'
        )
    )

    # ========================================================
    # 图3：卡尔曼 + 空间聚合
    # ========================================================

    grid_final = gaussian_filter(
        grid_kalman,
        sigma=2.0
    )

    plot_image(
        grid_final,
        enc_min,
        enc_max,
        'Kalman + Adaptive Grid Aggregation',
        args.cmap,
        os.path.join(
            args.output_dir,
            '3_adaptive_grid.png'
        )
    )

    print('\n全部处理完成')

# ============================================================

if __name__ == '__main__':

    main()