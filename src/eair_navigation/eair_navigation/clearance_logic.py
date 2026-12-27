#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""clearance_logic.py — 「壁にどこまで近づいてよいか」をマスター値から導出する.

2026-08-14 新設（Issue-23 / N23-1）。設計の背景・不変条件の一覧は
`src/eair_bringup/config/robot_geometry.yaml` の冒頭コメントを参照。

要点だけ再掲すると、以前は各ノードが独立した閾値パラメータを持ち、しかも
**原点が3種類混在**していた（footprint前端／LiDAR生レンジ／地図EDTの中心）。
そのため N15-11 が「GUARD と揃える」つもりで数値をコピーした箇所が、
その後 GUARD 側だけ動いたときに静かに取り残された。

そこで「値を揃える」のをやめ、マスター `robot_safety_clearance_m`
（base_link 中心から正面障害物までの最小距離）から各機能が自分の原点へ
換算して導出する形にした。
"""


def derive_clearance(master_m: float, delta_m: float,
                     origin_offset_m: float) -> float:
    """マスター値から、呼び出し側の基準における閾値を導出する.

    Args:
        master_m: `robot_safety_clearance_m`。base_link 中心から正面障害物
            までの最小距離 [m]。
        delta_m: その機能の差分 [m]。0.0 でマスターと同一線、正で緩く
            （＝より手前で反応）、負で厳しく振る舞う。
        origin_offset_m: 呼び出し側の測定原点が base_link からどれだけ前に
            あるか [m]。footprint前端基準なら `robot_footprint_front_m`、
            LiDAR の生レンジ基準なら `robot_lidar_offset_x_m`、地図EDT の
            ように中心基準ならば 0.0.

    Returns:
        呼び出し側の基準で比較に使える閾値 [m]。原点が閾値より前にある
        （＝計算結果が負になる）場合は 0.0 にクランプする——負の距離は
        「どんな観測値も閾値を下回らない」＝ゲートが常に無効という意味に
        なってしまい、安全機構としては最悪の壊れ方をするため.
    """
    return max(0.0, float(master_m) + float(delta_m) - float(origin_offset_m))
