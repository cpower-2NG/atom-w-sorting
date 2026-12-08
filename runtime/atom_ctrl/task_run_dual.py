#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""task_run_dual.py —— 双臂同时执行器（原型；先离线/低速验证，再上机）。

输入：plan_dual.py 产出的 `dual_plan.json`。
行为：
    - mode=simultaneous：两臂按段配对，用保持器的一条 move（同时带 left_arm/right_arm）
      lockstep 执行；双手用同一个 HandCommander 同时闭合/张开；
    - mode=sequential：直接右臂 task_run.py --go，然后左臂 task_run.py --go（无 --stop-after）；
    - 预检失败且尚未运动时，默认回退 sequential（--no-fallback 关闭）。

重要边界（原型）：
    - **没有实现 task_run 的重力下垂闭环校正**：路径直接用规划 q0/q1，先在低速/空载下验证；
    - 保持器仍是唯一写 rt/upper/cmd 的进程；本脚本只写保持器的 move 指令文件；
    - 手仍只写 rt/hands/cmd；同时闭合用 HandCommander.move 的 12 通道目标；
    - 任何一段 ABORT/REJECTED、任一手未夹住/未松开会立即停止，不回退已运动的段。

用法（PC2，calib_clean venv）：
    ~/atom_calib_clean/.venv/bin/python ~/atom_ctrl/task_run_dual.py \
      --plan ~/atom_ctrl/plans/dual_xxx/dual_plan.json --go
"""
from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
import time

HOME = os.path.expanduser("~")
CTRL = os.path.join(HOME, "atom_ctrl")
CALIB = os.path.join(HOME, "atom_calib_clean")
SORTING = os.environ.get("ATOM_ROOT", os.path.join(HOME, "atom_sorting"))
# 注意顺序：atom_sorting 的 atom_skill 是常规包，会遮蔽 ~/atom_calib_clean 的 atom_skill.tools；
# 手控（calibrate_a2/hand_ctl）只在 calib_clean 里，所以 CALIB 必须排在 SORTING 前面。
if SORTING not in sys.path:
    sys.path.insert(0, SORTING)
if CALIB not in sys.path:
    sys.path.insert(0, CALIB)
if CTRL not in sys.path:
    sys.path.insert(0, CTRL)
os.environ.setdefault("CYCLONEDDS_URI", "file://%s/config/cyclonedds.xml" % CALIB)
os.environ.setdefault("PYTHONDONTWRITEBYTECODE", "1")

HOLD_STALL_DEG = 8.0
THUMB_STALL_DEG = 4.0
POSE_TOL_DEG = 7.0
REF_TOL_DEG = 3.0
FINGER_OPEN = 176.7
THUMB_OPEN = (53.6, 165.0)


def _now():
    return time.strftime("%H:%M:%S")


class DualRunner:
    def __init__(self, plan, log_dir, go=False, fallback=True):
        self.P = plan
        self.go = go
        self.fallback = fallback
        self.started = time.time()
        os.makedirs(log_dir, exist_ok=True)
        self.log_path = os.path.join(log_dir, time.strftime("task_run_dual_%Y%m%d_%H%M%S.jsonl"))
        self._lf = open(self.log_path, "a", encoding="utf-8")
        self.HCMD = None
        self.dds = None
        self.cmder = None

    def log(self, ev, **kw):
        d = dict(t=round(time.time() - self.started, 2), event=ev, **kw)
        self._lf.write(json.dumps(d, ensure_ascii=False) + "\n")
        self._lf.flush()
        print("[%s] %s %s" % (_now(), ev, " ".join("%s=%s" % (k, v) for k, v in kw.items())))

    def say(self, ok, msg):
        print(("[OK] " if ok else "[FAIL] ") + msg)
        return ok

    # ---------------- 保持器 ----------------
    def open_holder(self):
        import hold_cmd as HCMD
        self.HCMD = HCMD
        self.cmd_file, self.state_file = HCMD.paths(False)

    def state(self):
        return self.HCMD.read_state(self.state_file) or {}

    def check_holder(self):
        st = self.state()
        probs = []
        if st.get("phase") != "HOLD":
            probs.append("phase=%s≠HOLD" % st.get("phase"))
        if int(st.get("fsm", -1)) != 2:
            probs.append("fsm=%s≠2" % st.get("fsm"))
        if int(st.get("upper_enabled", -1)) != 17:
            probs.append("upper_enabled=%s≠17" % st.get("upper_enabled"))
        if st.get("move") and st["move"].get("status") == "RUNNING":
            probs.append("保持器已有动作段在跑")
        if probs:
            return False, "；".join(probs)
        return True, "HOLD/FSM2/17轴"

    def ref_deg(self):
        r = self.state().get("ref_deg")
        if not r or len(r) != 17:
            raise RuntimeError("读不到保持器 ref_deg")
        return r

    def check_refs(self, q0R, q0L):
        r = self.ref_deg()
        dR = max(abs(float(r[8 + k]) - float(q0R[k])) for k in range(7))
        dL = max(abs(float(r[1 + k]) - float(q0L[k])) for k in range(7))
        if max(dR, dL) > REF_TOL_DEG:
            return False, "保持器参考与计划起点偏差 右%.2f°/左%.2f° > %.1f°" % (dR, dL, REF_TOL_DEG)
        return True, "参考一致 右%.2f°/左%.2f°" % (dR, dL)

    def dual_move(self, pair):
        q0R = [float(v) for v in pair["right"]["q0_deg"]]
        q1R = [float(v) for v in pair["right"]["q1_deg"]]
        q0L = [float(v) for v in pair["left"]["q0_deg"]]
        q1L = [float(v) for v in pair["left"]["q1_deg"]]
        ok, why = self.check_refs(q0R, q0L)
        if not ok:
            return self.say(False, "段 %s：%s" % (pair["name"], why))
        mclass = pair.get("motion_class", "fine")
        vcap = 16.0 if mclass == "transit" else 8.0
        dmax = max(max(abs(a - b) for a, b in zip(q1R, q0R)),
                   max(abs(a - b) for a, b in zip(q1L, q0L)))
        dur = max(float(pair.get("dur_s") or 0.0), 1.5 * dmax / vcap if vcap > 0 else 1.0, 0.3)
        # 再按保持器上限压一次（validate_move 会拒绝超限）
        cid = int(time.time() * 1000) % 1000000000
        cmd = {"id": cid, "cmd": "move",
               "axes": {"left_arm": q1L, "right_arm": q1R},
               "expect_now_deg": {"left_arm": q0L, "right_arm": q0R},
               "dur_s": round(dur, 3), "motion_class": mclass}
        self.HCMD.write_cmd(cmd, self.cmd_file)
        st, info = self.HCMD.wait_result(cid, max(10.0, dur + 20.0), self.state_file)
        self.log("DUAL-MOVE", name=pair["name"], status=st, dur=round(dur, 2), dmax=round(dmax, 2),
                 err=info.get("err_deg"), reason=info.get("reason"))
        if st != "DONE":
            return self.say(False, "段 %s 保持器返回 %s：%s" % (pair["name"], st, info.get("reason")))
        err = info.get("err_deg")
        if err is not None and float(err) > POSE_TOL_DEG:
            return self.say(False, "段 %s 跟踪误差 %.1f° > %.1f°" % (pair["name"], float(err), POSE_TOL_DEG))
        return True

    # ---------------- 手 ----------------
    def open_hands(self):
        from atom_skill.tools.calibrate_a2 import ReadOnlyAtomDDS
        from atom_skill.tools import hand_ctl as HCTL
        self.HCTL = HCTL
        self.dds = ReadOnlyAtomDDS()
        time.sleep(0.5)
        self.cmder = HCTL.HandCommander(self.dds, HCTL.GAINS["sdk"], self.log_path,
                                        allow_fsm1=False, layout="right-first")

    def h12(self):
        q, _ = self.HCTL.fresh_hands_q_deg(self.dds)
        return None if q is None else [float(v) for v in q]

    def hand_move(self, target12, species, what, contact_stop=None):
        ok = bool(self.cmder.move(target12, float(species), 0.5, what, contact_stop=contact_stop))
        return ok

    def dual_preshape(self):
        cur = self.h12()
        if cur is None:
            return self.say(False, "读不到 hands/state")
        prR = [float(v) for v in (self.P["right"].get("hand") or {}).get("preshape", [140, 140, 140, 140, 53.6, 90])]
        prL = [float(v) for v in (self.P["left"].get("hand") or {}).get("preshape", prR)]
        tgt = list(cur)
        tgt[0:6] = prR
        tgt[6:12] = prL
        if not self.hand_move(tgt, 40.0, "dual preshape"):
            return self.say(False, "双手预置失败")
        self.log("HAND-PREGATE", ok=True, cmd=tgt)
        return True

    def dual_grasp(self):
        hR = self.P["right"].get("hand") or {}
        hL = self.P["left"].get("hand") or {}
        fqR = float(hR.get("finger_q", 75.0))
        fqL = float(hL.get("finger_q", fqR))
        tpR = float(hR.get("thumb_press", 38.0))
        trR = float(hR.get("thumb_rot", 90.0))
        tpL = float(hL.get("thumb_press", tpR))
        trL = float(hL.get("thumb_rot", trR))
        cur = self.h12()
        if cur is None:
            return self.say(False, "读不到 hands/state")
        # 四指同时合拢（左右两侧同时）
        tgt = list(cur)
        for i in range(4):
            tgt[i] = fqR
            tgt[6 + i] = fqL
        if not self.hand_move(tgt, 40.0, "dual fingers",
                              contact_stop={"offset": 0, "channels": [0, 1, 2, 3, 6, 7, 8, 9],
                                            "threshold_deg": 8.0, "min_frames": 3, "squeeze_deg": None}):
            return self.say(False, "双手四指合拢失败")
        m = self.h12()
        if m is None:
            return self.say(False, "合拢后读不到 hands/state")
        conR = [m[i] >= fqR + HOLD_STALL_DEG for i in range(4)]
        conL = [m[6 + i] >= fqL + HOLD_STALL_DEG for i in range(4)]
        self.log("HAND-FINGER", right=m[0:6], left=m[6:12], contact_right=conR, contact_left=conL)
        if sum(conR) < 2 or sum(conL) < 2:
            return self.say(False, "手指接触不足：右 %d/4、左 %d/4（要求各 ≥2）" % (sum(conR), sum(conL)))
        # 拇指同时下压/对掌
        tgt = list(m)
        tgt[4], tgt[5] = tpR, trR
        tgt[10], tgt[11] = tpL, trL
        if not self.hand_move(tgt, 30.0, "dual thumbs",
                              contact_stop={"offset": 0, "channels": [4, 5, 10, 11],
                                            "threshold_deg": 4.0, "min_frames": 3, "squeeze_deg": None}):
            return self.say(False, "双手拇指动作失败")
        m2 = self.h12()
        self.log("HAND-THUMB", right=m2[0:6] if m2 else None, left=m2[6:12] if m2 else None)
        return True

    def holding(self, tag):
        m = self.h12()
        if m is None:
            return self.say(False, "读不到 hands/state")
        hR = self.P["right"].get("hand") or {}
        hL = self.P["left"].get("hand") or {}
        fqR = float(hR.get("finger_q", 75.0))
        fqL = float(hL.get("finger_q", fqR))
        bR = sum(1 for i in range(4) if m[i] >= fqR + HOLD_STALL_DEG)
        bL = sum(1 for i in range(4) if m[6 + i] >= fqL + HOLD_STALL_DEG)
        self.log("HOLDING", tag=tag, right=m[0:6], left=m[6:12], blocked_right=bR, blocked_left=bL)
        if bR < 2 or bL < 2:
            return self.say(False, "%s：被挡手指 右%d/左%d <2，瓶可能滑出" % (tag, bR, bL))
        return True

    def dual_release(self):
        cur = self.h12()
        if cur is None:
            return self.say(False, "读不到 hands/state")
        tgt = list(cur)
        for i in range(4):
            tgt[i] = FINGER_OPEN
            tgt[6 + i] = FINGER_OPEN
        if not self.hand_move(tgt, 40.0, "dual fingers open"):
            return self.say(False, "双手四指张开失败")
        cur = self.h12() or tgt
        tgt = list(cur)
        tgt[4], tgt[5] = THUMB_OPEN
        tgt[10], tgt[11] = THUMB_OPEN
        if not self.hand_move(tgt, 30.0, "dual thumbs open"):
            return self.say(False, "双手拇指松开失败")
        m = self.h12()
        self.log("RELEASE", right=m[0:6] if m else None, left=m[6:12] if m else None)
        return True

    # ---------------- 顺序回退 ----------------
    def _arm_cmd(self, side, key):
        py = os.path.join(CALIB, ".venv", "bin", "python")
        py = py if os.path.exists(py) else sys.executable
        path = os.path.join(self.P[f"{key}_dir"], "task_plan.json")
        cmd = [py, "-I", "-X", "utf8", os.path.join(CTRL, "task_run.py"),
               "--plan", path, "--arm", side]
        if self.go:                       # 没有 --go 时必须只做预检，绝不动臂
            cmd += ["--go", "--auto-retreat"]
        return cmd

    def sequential(self):
        for side, key in (("right", "right"), ("left", "left")):
            cmd = self._arm_cmd(side, key)
            self.log("SEQ-START", side=side, cmd=cmd, go=self.go)
            rc = subprocess.run(cmd).returncode
            self.log("SEQ-DONE", side=side, rc=rc)
            if rc != 0:
                return self.say(False, "顺序%s %s 臂失败 rc=%s" % ("执行" if self.go else "预检", side, rc))
        return True

    def single(self, side):
        cmd = self._arm_cmd(side, side)
        self.log("SINGLE-START", side=side, cmd=cmd, go=self.go)
        rc = subprocess.run(cmd).returncode
        self.log("SINGLE-DONE", side=side, rc=rc)
        return self.say(rc == 0, "单臂 %s %s rc=%s" % (side, "执行" if self.go else "预检", rc))

    def run(self):
        self.open_holder()
        ok, why = self.check_holder()
        if not ok:
            self.log("PRECHECK", ok=False, reason=why)
            return self.say(False, "保持器预检失败：%s（未动）" % why)
        self.log("PRECHECK", ok=True, reason=why, plan=self.P.get("mode"))
        mode = self.P.get("mode")
        if mode == "single_right":
            return self.single("right")
        if mode == "single_left":
            return self.single("left")
        if mode == "sequential":
            return self.sequential()
        if not self.P.get("executable", True):
            return self.say(False, "计划标记 offline/不可执行；重新现场规划")
        pairs = self.P.get("pairs") or []
        if not pairs:
            return self.say(False, "dual_plan 没有 pairs")
        phasesR = {p.get("name"): p.get("segments", []) for p in self.P["right"].get("phases", [])}
        byname = {p["name"]: p for p in pairs}
        # 预检两臂 task_run dry-run；失败且未运动 -> 回退顺序
        if self.go:
            py = os.path.join(CALIB, ".venv", "bin", "python")
            py = py if os.path.exists(py) else sys.executable
            for key, side in (("right", "right"), ("left", "left")):
                path = os.path.join(self.P[f"{key}_dir"], "task_plan.json")
                r = subprocess.run([py, "-I", "-X", "utf8", os.path.join(CTRL, "task_run.py"),
                                    "--plan", path, "--arm", side], capture_output=True, text=True,
                                   encoding="utf-8", errors="replace")
                self.log("SEQ-PRECHECK", side=side, rc=r.returncode)
                if r.returncode != 0:
                    if self.fallback:
                        self.log("FALLBACK", reason="%s臂 task_run 预检失败" % side)
                        return self.sequential()
                    return self.say(False, "%s臂 task_run 预检失败 rc=%s" % (side, r.returncode))
        if not self.go:
            return self.say(True, "dry-run：预检通过，未发送任何指令（加 --go 才执行）")
        self.open_hands()
        try:
            if not self.dual_preshape():
                return False
            # 按 phases 顺序执行段；grasp/release 在相位边界插入
            for ph in self.P["right"].get("phases", []):
                nm = ph.get("name")
                if nm == "preshape":
                    continue
                if nm == "grasp":
                    if not self.dual_grasp():
                        return False
                    continue
                if nm == "release":
                    if not self.dual_release():
                        return False
                    continue
                # plan_dual 会把一侧拆分的段（如 lift->transit#1/#2）合并成一个配对，
                # 所以优先按 pairs 的 phase 执行；没有 phase 信息时再按段名查。
                pp = [x for x in pairs if x.get("phase") == nm]
                if pp:
                    for pair in pp:
                        if not self.dual_move(pair):
                            return False
                else:
                    for segname in ph.get("segments", []):
                        if segname not in byname:
                            return self.say(False, "相位 %s 的段 %s 没有配对" % (nm, segname))
                        if not self.dual_move(byname[segname]):
                            return False
                if nm in ("lift_short", "place"):
                    if not self.holding(nm):
                        return False
            self.log("TASK-DONE", ok=True)
            return True
        finally:
            try:
                self.cmder.close()
            except Exception:
                pass
            try:
                self.dds.close()
            except Exception:
                pass


def main():
    ap = argparse.ArgumentParser(description="双臂同时执行器（原型）")
    ap.add_argument("--plan", required=True, help="plan_dual.py 输出的 dual_plan.json")
    ap.add_argument("--go", action="store_true", help="真正执行；否则只预检")
    ap.add_argument("--no-fallback", action="store_true", help="预检失败时不回退顺序")
    ap.add_argument("--log-dir", default=os.path.join(CTRL, "logs"))
    args = ap.parse_args()
    plan = json.load(open(args.plan, "r", encoding="utf-8"))
    runner = DualRunner(plan, args.log_dir, go=args.go, fallback=not args.no_fallback)
    ok = runner.run()
    runner._lf.close()
    return 0 if ok else 3


if __name__ == "__main__":
    sys.exit(main())
