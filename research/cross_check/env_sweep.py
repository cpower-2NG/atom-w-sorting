# -*- coding: utf-8 -*-
"""离线环境网格扫描：HIPS_MM(升降高度) × EDGE_MM(盆骨前端→桌前沿) × 四份计划。
只读本地采集，不碰机器人。输出 CSV 汇总（ok/失败原因/关节余量/瓶壁余量）。
用法: python -I -X utf8 env_sweep.py [--jobs 6] [--h 511.8,530,...] [--d 210,220,...]
"""
import argparse, concurrent.futures, csv, json, math, os, re, subprocess, sys

WS = r"<团队工作区>"
PLANNER = os.path.join(WS, "work", "cross_check", "plan_task_cross_shift.py")
OUT = os.path.join(WS, "work", "cross_check", "env_sweep")
CFG = os.path.join(WS, "work", "offline_pc2", "atom_sorting")
SDK = os.path.join(WS, "work", "grasp_integration", "offline_env", "ref")
YOLO = os.path.join(WS, "work", "offline_pc2", "atom_sorting", "models", "best_atomw_v3.pt")

PLANS = [
    dict(tag="A_orange_R", arm="right", cls="orange_bottle", cap="layoutA_1620", off="40,20,3"),
    dict(tag="A_green_L", arm="left", cls="green_bottle", cap="layoutA_1620", off="20,0,3"),
    dict(tag="B_orange_L", arm="left", cls="orange_bottle", cap="layoutB_1626", off="40,20,3"),
    dict(tag="B_green_R", arm="right", cls="green_bottle", cap="layoutB_1626", off="40,20,3"),
]


def wall_clearance(plan_path, log_txt, r=25.0):
    """瓶中心( TCP + 35mm 沿手 X ) 到篮近壁外表面(x_near+45) 的距离。"""
    try:
        sys.path.insert(0, CFG)
        sys.path.insert(0, os.path.join(CFG, "atom_skill"))
        import numpy as np, yaml
        from atom_skill.kinematics import AtomKinematics
        cfg = yaml.safe_load(open(os.path.join(CFG, "config", "robot_config.yaml"), encoding="utf-8"))
        kin = AtomKinematics.from_config(cfg)
        j = json.load(open(plan_path, encoding="utf-8"))
        arm = j["arm"]
        q = j["waypoints_deg"]["hover"]
        waist = float(j["state"]["waist_deg"])
        T = kin.fk_arm_se3(arm + "_arm", np.radians(q), waist_q_rad=np.radians(waist), use_tcp=True)
        tcp = T[:3, 3] * 1000.0
        bottle_x = tcp[0] + 35.0 * T[0, 0]
        m = re.search(r"近沿：.*?x=(\d+)", log_txt)
        if not m:
            return None
        return round(float(bottle_x - r - (float(m.group(1)) + 45.0)), 1)
    except Exception:
        return None


def run_one(plan, h, d):
    tag = "%s_h%s_d%s" % (plan["tag"], h, d)
    out = os.path.join(OUT, tag)
    log = out + ".log"
    env = os.environ.copy()
    env.update({
        "HIPS_MM": str(h), "EDGE_MM": str(d),
        "ATOM_ROOT": CFG, "ATOM_SDK_CFG": SDK, "ATOM_YOLO": YOLO,
        "OMP_NUM_THREADS": "2", "MKL_NUM_THREADS": "2",
    })
    cmd = [sys.executable, "-I", "-X", "utf8", PLANNER, "--offline",
           "--capture-dir", os.path.join(WS, "work", "cross_check", plan["cap"]),
           "--out", out, "--arm", plan["arm"], "--target-cls", plan["cls"],
           "--grasp-offset", plan["off"]]
    with open(log, "w", encoding="utf-8", errors="replace") as f:
        subprocess.run(cmd, env=env, stdout=f, stderr=subprocess.STDOUT, cwd=WS)
    txt = open(log, encoding="utf-8", errors="replace").read()
    ok = "已保存" in txt and "ok=True" in txt
    blocks = re.findall(r"\[BLOCK\]\s*([^\r\n]+)", txt)
    m_j = re.search(r"关节限位余量 rise ([\d.]+)°\(j(\d)\) / over ([\d.]+)°\(j(\d)\) / hover ([\d.]+)°\(j(\d)\)", txt)
    m_h = re.search(r"hover TCP=\[([-\d.]+), ([-\d.]+), ([-\d.]+)\]\s*离桌\s*([-\d.]+)\s*手倾斜\s*(\d+)°", txt)
    m_b = re.search(r"瓶底相对篮沿\s*([+\-]?\d+)", txt)
    m_r = re.search(r"拟合半径\s*([\d.]+)", txt)
    m_x = re.search(r"篮心约 \[[^\]]+\].*?盒内候选\s*(\d+)/(\d+)", txt)
    row = dict(plan=plan["tag"], H=h, D=d, ok=int(ok),
               block="" if ok else (blocks[-1] if blocks else "unknown"),
               jr=None, jo=None, jh=None, jr_j=None, jo_j=None, jh_j=None,
               hv_x=None, hv_z=None, tilt=None, bottom=None, r_fit=None,
               in_box=None, wall=None)
    if m_j:
        row.update(jr=float(m_j.group(1)), jr_j=int(m_j.group(2)),
                   jo=float(m_j.group(3)), jo_j=int(m_j.group(4)),
                   jh=float(m_j.group(5)), jh_j=int(m_j.group(6)))
    if m_h:
        row.update(hv_x=float(m_h.group(1)), hv_z=float(m_h.group(3)), tilt=int(m_h.group(5)))
    if m_b:
        row["bottom"] = int(m_b.group(1))
    if m_r:
        row["r_fit"] = float(m_r.group(1))
    if m_x:
        row["in_box"] = "%s/%s" % (m_x.group(1), m_x.group(2))
    if ok:
        row["wall"] = wall_clearance(os.path.join(out, "task_plan.json"), txt)
    return row


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--h", default="511.8,530,550,570,590")
    ap.add_argument("--d", default="210,220,240,250,260,280")
    args = ap.parse_args()
    hs = [float(v) for v in args.h.split(",")]
    ds = [float(v) for v in args.d.split(",")]
    os.makedirs(OUT, exist_ok=True)
    jobs = [(p, h, d) for p in PLANS for h in hs for d in ds]
    print("total jobs:", len(jobs), "H=", hs, "D=", ds, "plans=", [p["tag"] for p in PLANS], flush=True)
    rows = []
    with concurrent.futures.ProcessPoolExecutor(max_workers=args.jobs) as ex:
        futs = [ex.submit(run_one, p, h, d) for p, h, d in jobs]
        for i, f in enumerate(concurrent.futures.as_completed(futs), 1):
            r = f.result()
            rows.append(r)
            print("[%d/%d] %s H=%s D=%s ok=%s %s" % (
                i, len(futs), r["plan"], r["H"], r["D"], r["ok"], r["block"][:60]), flush=True)
    keys = ["plan", "H", "D", "ok", "block", "jr", "jr_j", "jo", "jo_j", "jh", "jh_j",
            "hv_x", "hv_z", "tilt", "bottom", "r_fit", "in_box", "wall"]
    csv_path = os.path.join(OUT, "summary.csv")
    with open(csv_path, "w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k) for k in keys})
    print("saved", csv_path, flush=True)


if __name__ == "__main__":
    main()
