# Copyright (c) 2026
# SPDX-License-Identifier: BSD-3-Clause
"""実機トラッキング検証の2ラン（nominal / corrected）を実測で重ねて作図。

replay_experiment.py が出した npz を2つ読み、各軸 (vx, vy) で
    desired u（両ラン共通の指令, 点線）
    measured nominal   （u をそのまま流した実測）   = 青
    measured corrected （u-E[d] を流した実測 ≈ u）  = オレンジ
を重ねる。corrected が desired に乗るほど「学習した補正が実機で効いている」。

pred_vs_correction 図の緑/オレンジ（計算値）を、この図では実測値で置き換える。
スタイルは plot-style-preferences.md（TNR / タイトル無 / grid 無 / 記号イタリック）。

使い方:
    python drone/analysis/plot_replay_compare.py --nominal A.npz --corrected B.npz
    python plot_replay_compare.py --nominal A.npz --corrected B.npz --no-show
"""
from __future__ import annotations

import argparse
import os

import numpy as np

INK = "#0b0b0b"
C_NOM = "#2a78d6"    # nominal  : 青
C_COR = "#eb6834"    # corrected: オレンジ
AX_SYM = [r"$v_x$", r"$v_y$"]


def _apply_style(plt):
    plt.rcParams.update({
        "font.family": "serif",
        "font.serif": ["Times New Roman", "Liberation Serif", "Nimbus Roman", "DejaVu Serif"],
        "mathtext.fontset": "stix",
        "axes.edgecolor": INK, "axes.labelcolor": INK,
        "text.color": INK, "xtick.color": INK, "ytick.color": INK,
        "axes.linewidth": 1.0,
    })


def make_figure(nom, cor, show=True, out="replay_compare.png", tmax=None):
    import matplotlib
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.ticker import MultipleLocator
    _apply_style(plt)

    def _clip(dat):
        t, ud, me = dat["t"], dat["u_des"], dat["meas"]
        if tmax is not None:
            m = t <= tmax
            t, ud, me = t[m], ud[m], me[m]
        return t, ud, me

    tn, ud_n, me_n = _clip(nom)
    tc, ud_c, me_c = _clip(cor)

    fig, axes = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
    for i, ax in enumerate(axes):
        # desired は両ラン共通なので nominal 側を基準に点線で
        ax.plot(tn, ud_n[:, i], "--", color=INK, lw=1.6, label=r"desired $u$")
        ax.plot(tn, me_n[:, i], color=C_NOM, lw=1.3, alpha=0.9,
                label="measured (nominal)")
        ax.plot(tc, me_c[:, i], color=C_COR, lw=1.6,
                label=r"measured (corrected, $u-\mathbb{E}[d]$)")
        ax.set_ylabel(f"{AX_SYM[i]}  [m/s]", fontsize=15)
        ax.tick_params(labelsize=11, colors=INK, width=1.0)
        for s in ("top", "right"):
            ax.spines[s].set_visible(False)

    axes[-1].set_xlabel(r"$t$  [s]", fontsize=15)
    axes[-1].xaxis.set_major_locator(MultipleLocator(5))
    axes[0].legend(fontsize=11, loc="upper right", framealpha=0.9, edgecolor=INK)
    fig.tight_layout()
    fig.savefig(out, dpi=150, bbox_inches="tight")
    print("[plot] saved:", out)

    # 追跡誤差の要約（desired への近さ）
    en = np.abs(me_n - ud_n).mean()
    ec = np.abs(me_c - ud_c).mean()
    print(f"[plot] mean|meas-desired|  nominal={en:.4f}  corrected={ec:.4f} m/s "
          f"({'改善' if ec < en else '悪化'} {100*(en-ec)/max(en,1e-9):+.1f}%)")
    if show:
        plt.show()


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="nominal/corrected 実測トラッキング比較図")
    p.add_argument("--nominal", required=True, help="mode=nominal の replay npz")
    p.add_argument("--corrected", required=True, help="mode=corrected の replay npz")
    p.add_argument("--out", default=None, help="出力 PNG（未指定は corrected と同ディレクトリ）")
    p.add_argument("--tmax", type=float, default=None, help="この秒までに切り出す")
    p.add_argument("--no-show", action="store_true")
    args = p.parse_args(argv)

    nom = np.load(args.nominal, allow_pickle=True)
    cor = np.load(args.corrected, allow_pickle=True)
    out = args.out or os.path.join(
        os.path.dirname(os.path.abspath(args.corrected)), "replay_compare.png")
    make_figure(nom, cor, show=not args.no_show, out=out, tmax=args.tmax)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
