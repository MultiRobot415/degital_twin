# Copyright (c) 2026
# SPDX-License-Identifier: BSD-3-Clause
"""実機収集 npz(3D) → SHIELD 再現リポジトリの 2D 形式へ変換する。

collect_real_rollouts.py の出力は 3D（x=[px,py,θ], u=[vx,vy,ω], d=[dx,dy,dθ]）。
一方 SHIELD 再現リポジトリ(202605_SHIELD)の CVAE 学習は完全に 2D
（d_dim=state_dim=action_dim=2）。yaw を今は切り捨て、xy だけにスライスして
学習側が読める `data/<name>.npz` を作る。

学習側は data["x"], data["u"], data["d"] を読むだけなので、キー名はそのまま。
**rollout_starts は残す**：境界を跨がない窓化（次のパッチ）で使うため
（残しても train_cvae.py は無視するので無害）。

使い方:
    # 最新ログを自動で拾って SHIELD の data/ に real_xy.npz を作る
    python to_shield_npz.py
    # 明示指定
    python to_shield_npz.py --in log/residual/2026-06-15/110424_rollouts.npz \\
        --out ~/research/202605_SHIELD/shield_reproduction/data/real_xy.npz
    python drone/analysis/to_shield_npz.py --in <npz> --out <npz>

そのあと（リポジトリ側で）:
    python scripts/cvae/train_cvae.py --data real_xy.npz --out cvae_real.pth
"""

from __future__ import annotations

import argparse
import glob
import os

import numpy as np

# SHIELD リポジトリの data ディレクトリ（存在すれば既定の出力先に使う）。
# 注意: SHIELD は別アカウント(taisei-uuu)の独立リポジトリなので、degital_twin と
# git 管理が混ざらないよう research の **外**（~/202605_SHIELD）に置いている。
DEFAULT_SHIELD_DATA = os.path.expanduser(
    "~/202605_SHIELD/shield_reproduction/data"
)


def _latest_log() -> str | None:
    """log/residual/<日付>/<時刻>_rollouts.npz のうち最新を返す。"""
    cands = sorted(glob.glob("log/residual/*/*_rollouts.npz"))
    return cands[-1] if cands else None


def clean_outliers(x2, u2, d2, rollout_starts, speed_cap: float, jump_thresh: float):
    """mocap 由来の飛び地（テレポート/ドロップ）を xy 実測速度ベースで除去する。

    判定（どちらか成立で除外）:
      - |measured|（=|u+d|）が speed_cap[m/s] 超過        … 非物理な過大速度
      - 隣接サンプルとの measured 速度ジャンプが jump_thresh 超過 … テレポート不連続
        （ロールアウト内でのみ計算。into/out どちらの跳ねも拾う）

    除去した点では **ロールアウトを分割**（境界を挿入）する。こうすると学習側の
    境界安全な窓化（train_cvae.build_context_dataset）が、飛び地に隣接する
    破損窓を跨がず、汚染データを学習に混ぜない。

    returns: (x2c, u2c, d2c, new_starts, n_removed)
    """
    N = len(d2)
    meas = u2 + d2
    sp = np.linalg.norm(meas, axis=1)
    starts = ([int(s) for s in rollout_starts]
              if rollout_starts is not None and len(rollout_starts) else [0])
    bounds = starts + [N]

    bad = sp > speed_cap
    for k in range(len(starts)):
        s0, s1 = bounds[k], bounds[k + 1]
        seg = meas[s0:s1]
        if len(seg) >= 2:
            dif = np.linalg.norm(np.diff(seg, axis=0), axis=1)
            jin = np.zeros(len(seg)); jin[1:] = dif
            jout = np.zeros(len(seg)); jout[:-1] = dif
            bad[s0:s1] |= np.maximum(jin, jout) > jump_thresh

    keep = ~bad
    # 除去点で分割しつつ new rollout_starts を作り直す
    orig = set(starts)
    new_starts, ni, prev = [], 0, None
    for i in range(N):
        if not keep[i]:
            continue
        if ni == 0 or prev != i - 1 or i in orig:
            new_starts.append(ni)
        ni += 1
        prev = i
    return (x2[keep], u2[keep], d2[keep],
            np.array(new_starts, dtype=int), int(bad.sum()))


def convert(in_path: str, out_path: str, clean: bool = True,
            speed_cap: float = 0.8, jump_thresh: float = 0.5) -> None:
    src = np.load(in_path)
    x, u, d = src["x"], src["u"], src["d"]
    if x.shape[1] < 2:
        raise ValueError(f"入力 x の次元が 2 未満: {x.shape}")

    # xy だけにスライス（θ/ω/dθ は捨てる）
    x2, u2, d2 = x[:, :2], u[:, :2], d[:, :2]
    starts = src["rollout_starts"] if "rollout_starts" in src.files else None

    if clean:
        n_before = len(x2)
        std_before = d2.std(0)
        x2, u2, d2, starts, n_removed = clean_outliers(
            x2, u2, d2, starts, speed_cap, jump_thresh)
        print(f"[clean] 飛び地除去: speed>{speed_cap} m/s or jump>{jump_thresh} m/s")
        print(f"   除外 {n_removed}/{n_before} 点 ({100*n_removed/max(n_before,1):.1f}%) → 残 {len(x2)}")
        print(f"   d(xy) std: {std_before} → {d2.std(0)}")
        print(f"   分割後 rollout_starts: {len(starts)} 本")

    out = {"x": x2, "u": u2, "d": d2}
    # 境界情報は残す（学習側の境界安全な窓化で使う）
    if starts is not None:
        out["rollout_starts"] = starts

    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    np.savez(out_path, **out)

    np.set_printoptions(precision=4, suppress=True)
    print(f"[convert] {in_path}  (3D, N={len(x)})")
    print(f"       -> {os.path.abspath(out_path)}  (2D, N={len(x2)})")
    print(f"   x2 shape={x2.shape}  u2 shape={u2.shape}  d2 shape={d2.shape}")
    print(f"   d(xy) mean={d2.mean(0)}  std={d2.std(0)}")
    if "rollout_starts" in out:
        rs = out["rollout_starts"]
        head = rs.tolist() if len(rs) <= 20 else rs.tolist()[:20] + ["..."]
        print(f"   rollout_starts: {len(rs)} 本 = {head}")
    else:
        print("   rollout_starts: 入力に無し（窓は境界を考慮せず滑る点に注意）")


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description="実機 3D npz → SHIELD 2D npz 変換")
    p.add_argument("--in", dest="in_path", default=None,
                   help="入力（未指定なら log/residual/ の最新 _rollouts.npz）")
    p.add_argument("--out", dest="out_path", default=None,
                   help=f"出力（未指定なら {DEFAULT_SHIELD_DATA}/real_xy.npz）")
    p.add_argument("--name", default="real_xy.npz",
                   help="既定出力先でのファイル名（既定 real_xy.npz）")
    p.add_argument("--no-clean", action="store_true",
                   help="mocap 飛び地除去をしない（既定は除去する）")
    p.add_argument("--speed-cap", type=float, default=0.8,
                   help="|measured| がこの m/s 超で除外（既定 0.8）")
    p.add_argument("--jump", type=float, default=0.5,
                   help="隣接 measured 速度ジャンプがこの m/s 超で除外（既定 0.5）")
    args = p.parse_args(argv)

    in_path = args.in_path or _latest_log()
    if in_path is None:
        print("[convert] 入力が見つからない（log/residual/ に *_rollouts.npz が無い）。"
              "--in で明示してください。")
        return 1

    out_path = args.out_path or os.path.join(DEFAULT_SHIELD_DATA, args.name)
    convert(in_path, out_path, clean=not args.no_clean,
            speed_cap=args.speed_cap, jump_thresh=args.jump)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
