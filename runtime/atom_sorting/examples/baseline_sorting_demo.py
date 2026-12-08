#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""赛事 Baseline 示例：基于 AtomSkill 的桌面饮料瓶分拣主循环（默认 dry_run=True 零风险仿真）。

参赛队可直接在此基础上替换：
- 视觉检测/分类/位姿估计算法；
- 分拣调度策略（双臂并发、优先级、防碰撞路径）；
- 抓取位姿优化（侧抓/斜抓/自适应升降高度）。
"""

from __future__ import annotations

import argparse
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from atom_skill import AtomSkill


def run_sorting_baseline(config_path: str, dry_run: bool = True, perception_source: str = "web_studio") -> int:
    with AtomSkill(config_path=config_path, dry_run=dry_run, allow_motion=False) as skill:
        rules = skill.cfg["perception"]["sorting_rules"]
        print(f"[Baseline] backend={skill.backend.name}, dry_run={skill.dry_run}, rules={rules}")

        # 1. 回到固定观察姿态（记住头部/腰部位姿，绕开内部装配外参误差）
        res = skill.go_observe_pose()
        print("go_observe_pose:", res)

        # 2. 感知桌面场景
        snap = skill.observe_scene(source=perception_source)
        bottles = snap.bottles(exclude_in_basket=True)
        baskets = snap.baskets()
        print(f"[Scene] source={snap.source}, bottles_on_table={len(bottles)}, baskets={list(baskets.keys())}")
        if snap.table_plane is not None:
            print(f"[Table] rmse={snap.table_plane.rmse_mm}mm, z_base={snap.table_plane.z_base_mm}mm")

        # 3. 逐瓶规划：挑选一个有 3D 坐标且有目标篮子的瓶子执行分拣原语
        for b in bottles:
            target_basket_cls = rules.get(b.cls_name)
            if not target_basket_cls or target_basket_cls not in baskets:
                print(f"  [Skip] {b.cls_name}: no target basket '{target_basket_cls}' detected")
                continue
            basket = baskets[target_basket_cls]
            if b.base_xyz_mm is None or basket.base_xyz_mm is None:
                print(f"  [Skip] {b.cls_name}: missing 3D coordinates")
                continue

            print(f"\n[Plan] {b.cls_name} @ {b.base_xyz_mm.round(1)}mm -> {target_basket_cls} @ {basket.base_xyz_mm.round(1)}mm")
            r_pick = skill.pick_bottle(b.base_xyz_mm, arm="auto")
            print("  pick_bottle:", r_pick.ok, r_pick.message)
            if not r_pick.ok:
                continue
            chosen_arm = r_pick.data["arm"]
            r_place = skill.place_in_basket(basket.base_xyz_mm, arm=chosen_arm)
            print("  place_in_basket:", r_place.ok, r_place.message)
            skill.go_home(arm=chosen_arm)
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Atom-W 饮料瓶分拣 Baseline Demo")
    ap.add_argument("--config", default=os.path.join(ROOT, "config", "robot_config.yaml"))
    ap.add_argument("--source", default="web_studio", choices=["web_studio", "realsense"])
    args = ap.parse_args()
    # 安全默认：Baseline 示例始终以 dry_run=True 运行；真机运行须经确认与标定校验后显式解锁
    return run_sorting_baseline(args.config, dry_run=True, perception_source=args.source)


if __name__ == "__main__":
    raise SystemExit(main())
