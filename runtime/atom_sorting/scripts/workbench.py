# -*- coding: utf-8 -*-
"""ATOM-W 抓取工作台（实时状态监控 + 计划预览）

设计原则
  - **只读**：只有 DDS DataReader，绝不创建 DataWriter
  - 不使能、不切 FSM、不下发任何关节指令
  - 实时显示状态 / 检测 / 计划 / 安全校验 / 动作时序
  - 有 ARM 开关，但当前代码里硬编码为 False，需要人工改源码才会动

启动
    cd ~/atom_sorting && ~/miniforge3/envs/Atom/bin/python scripts/workbench.py --port 8899
浏览器
    http://192.168.8.13:8899

页面能力
    1. 实时状态卡：FSM / 使能 / 报警 / 腰头角 / 双臂关节角 / 升降高度
    2. 一键"分析当前画面"：采图 -> YOLO -> 3D -> 任务规划 -> 轨迹仿真
    3. 安全总览：每任务的净空 / 误差预算 / 姿态健康度
    4. 动作时序表：臂动作与手动作交织，标出夹紧/松开时刻
    5. 计划 JSON 导出
"""
from __future__ import annotations
import argparse
import json
import math
import os
import sys
import threading
import time
import traceback

import numpy as np
import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "scripts"))
sys.path.insert(0, os.path.join(ROOT, "atom_skill"))

ALLOW_MOTION = False        # ← 硬锁。工作台只读，绝不改这个值

CFG_PATH = os.path.join(ROOT, "config", "robot_config.yaml")
CAL_PATH = os.path.join(ROOT, "config", "calibration.yaml")

from atom_skill.kinematics import AtomKinematics
from atom_skill.perception import CameraIntrinsics, CameraExtrinsics
from atom_skill.collision_volume import CollisionVolume
from atom_skill.task_planner import (TaskPlanner, SORTING_RULES,
                                     sample_basket_candidates, check_grasp_width,
                                     PALM_HALF_MM)
import pipeline as PL
from trajectory_sim import TrajectorySim

STATE = {
    "robot": {}, "detections": [], "plan": None, "sim": [],
    "error": None, "busy": False, "last_update": 0.0,
    "history": [],
}
LOCK = threading.Lock()


# ---------------------------------------------------------------------------
# 只读状态
# ---------------------------------------------------------------------------
def read_status():
    """纯只读：RPC 查 FSM + DDS 读关节。绝不写。"""
    out = {}
    try:
        import sys as _s
        _s.path.insert(0, os.path.expanduser("~/atom_sorting/atom_skill/dds"))
        os.environ["CYCLONEDDS_URI"] = (
            '<CycloneDDS><Domain Id="0"><General><Interfaces>'
            '<NetworkInterface name="enp111s0" priority="default" multicast="true"/>'
            '</Interfaces><AllowMulticast>spdp</AllowMulticast>'
            '<MaxMessageSize>65500B</MaxMessageSize>'
            '<DontRoute>true</DontRoute></General></Domain></CycloneDDS>')
        from cyclonedds.domain import DomainParticipant
        from cyclonedds.topic import Topic
        from cyclonedds.sub import DataReader
        from dobot_atom.msg import dds_

        dp = DomainParticipant(0)
        r_up = DataReader(dp, Topic(dp, "rt/upper/state", dds_.UpperState_))
        r_lo = DataReader(dp, Topic(dp, "rt/lower/state", dds_.LowerState_))
        r_nd = DataReader(dp, Topic(dp, "rt/main/nodes/state", dds_.MainNodesState_))
        r_pw = DataReader(dp, Topic(dp, "rt/power/state", dds_.PowerState_))
        time.sleep(0.7)

        ups = [s for s in r_up.take(64) if s]
        los = [s for s in r_lo.take(64) if s]
        nds = [s for s in r_nd.take(16) if s]
        pws = [s for s in r_pw.take(16) if s]
        R2D = 180.0 / math.pi

        if ups:
            u = ups[-1]
            q = [float(m.q) * R2D for m in u.motor_state[:17]]
            out["fsm"] = int(u.fsm_id)
            out["waist_deg"] = round(q[0], 2)
            out["left_arm_deg"] = [round(v, 2) for v in q[1:8]]
            out["right_arm_deg"] = [round(v, 2) for v in q[8:15]]
            out["head_deg"] = [round(v, 2) for v in q[15:17]]
            out["upper_control"] = bool(u.is_upper_control)
        if los:
            lo = los[-1]
            hips = [float(lo.motor_state[i].q) * R2D for i in range(3)]
            out["hips_q_deg"] = [round(v, 2) for v in hips]
            out["hips_height_mm"] = round(
                (0.300 * math.cos(math.radians(hips[0]))
                 + 0.400 * math.cos(math.radians(hips[0] + hips[1]))) * 1000.0, 1)
        if nds:
            n = nds[-1]
            # MainNodesState_ 成员是 AxisStateInfo_ 数组：
            #   left_leg[6] right_leg[6] waist(单个) left_arm[7] right_arm[7] head[2]
            # 使能判定：servo_state == 3
            nodes = {}

            def _summ(arr, name, only=None):
                if arr is None:
                    return
                lst = [arr] if hasattr(arr, "servo_state") else list(arr)
                if only is not None:
                    lst = lst[:only]
                en = sum(1 for a in lst if int(getattr(a, "servo_state", 0)) == 3)
                lim = []
                for i, a in enumerate(lst):
                    if int(getattr(a, "pos_err_code", 0)) != 0:
                        lim.append([i, "pos"])
                    if int(getattr(a, "error_code", 0)) != 0:
                        lim.append([i, "err"])
                nodes[name] = {"enabled": en, "total": len(lst), "limit_err": lim}

            _summ(getattr(n, "waist", None), "waist")
            _summ(getattr(n, "left_arm", None), "left_arm")
            _summ(getattr(n, "right_arm", None), "right_arm")
            _summ(getattr(n, "head", None), "head")
            _summ(getattr(n, "left_leg", None), "lift", only=3)
            out["nodes"] = nodes
        if pws:
            p = pws[-1]
            # 官方字段：weak_power_voltage / strong_power_voltage（单位 0.01V）
            wv = float(getattr(p, "weak_power_voltage", 0))
            sv = float(getattr(p, "strong_power_voltage", 0))
            out["power"] = {"weak_V": round(wv / 100.0, 2),
                            "strong_V": round(sv / 100.0, 2),
                            "err": int(getattr(p, "error_code", 0))}
        out["ok"] = True
    except Exception as e:
        out["ok"] = False
        out["error"] = "%s: %s" % (type(e).__name__, e)
    out["ts"] = time.time()
    return out


# ---------------------------------------------------------------------------
# 分析（采图 -> 规划 -> 仿真）
# ---------------------------------------------------------------------------
def analyze(use_live_camera=True, image=None, depth=None):
    with LOCK:
        STATE["busy"] = True
        STATE["error"] = None
    try:
        cfg = yaml.safe_load(open(CFG_PATH, encoding="utf-8"))
        calib_dict = yaml.safe_load(open(CAL_PATH, encoding="utf-8"))
        kin = AtomKinematics.from_config(cfg)
        calib = CameraExtrinsics(calib_dict)

        import cv2
        if use_live_camera:
            # 原子化采集：帧与位姿严格对齐，避免阻尼态头部漂移污染外参
            img, d, intr, st, cap_meta = PL.grab_frame_with_pose()
            with LOCK:
                STATE["capture"] = cap_meta
        else:
            img = cv2.imread(image)
            d = np.load(depth).astype(np.float32)
            H, W = img.shape[:2]
            s = W / 1280.0
            intr = CameraIntrinsics(fx=PL.K_D455["fx"] * s, fy=PL.K_D455["fy"] * s,
                                    cx=PL.K_D455["cx"] * s, cy=PL.K_D455["cy"] * s,
                                    width=W, height=H, depth_scale=0.001)
            pf = image.replace("_rgb.png", "_pose.json")
            st = json.load(open(pf)) if os.path.exists(pf) else PL.read_live_pose()

        waist, head = st["waist_deg"], st["head_deg"]
        objs, plane = PL.detect_and_locate(img, d, intr, calib, waist, head)
        tz = None if plane is None else plane.z_base_mm

        basket_cands = {}
        for o in objs:
            if "basket" in o["cls"]:
                basket_cands[o["cls"]] = sample_basket_candidates(
                    o["bbox"], d, intr, calib, waist, head, tz)

        cvol = None
        try:
            T_bc = calib.get_T_base_cam(waist, head[0], head[1])
            cvol = CollisionVolume(cell_mm=10.0).build(d, intr, T_bc)
        except Exception:
            pass

        tp = TaskPlanner(kin, cfg, cvol=cvol, table_z_mm=tz)
        plan = tp.build(objs, basket_cands, st)

        # ---- 轨迹仿真 ----
        sim_out = []
        for t in plan["tasks"]:
            if not t["ok"]:
                continue
            arm = t["arm"]
            key = "left_arm_deg" if arm == "left_arm" else "right_arm_deg"
            tbl = (t["pick"].get("target_base_mm") or t["pick_xyz"])
            excl_t = (float(tbl[0]), float(tbl[1]), 45.0) if tbl and len(tbl) >= 2 else None
            sim = TrajectorySim(kin, cvol=cvol, table_z_mm=tz,
                                margin_mm=float(cfg["robot"]["safety"].get("table_z_margin_mm", 25.0)),
                                exclude_xy=excl_t)
            q = list(st[key])
            p_cur = kin.fk_arm_pose(arm, q, waist_q_deg=waist, use_tcp=True)
            ok_cur, _m = kin.check_workspace(arm, p_cur, table_z_mm=tz,
                                             table_z_margin_mm=25.0)
            segs = []
            if not ok_cur:
                home = cfg.get("home_pose_deg", {}).get(
                    "right_arm" if arm == "right_arm" else "left_arm")
                if home:
                    r = sim.check_segment(arm, q, home, waist, "回到预备位", is_recovery=True)
                    segs.append({"name": "回到预备位", "ok": r["safety_violations"] == 0,
                                 "dur": r["duration_s"], "dq": r["max_joint_delta_deg"],
                                 "z": r["z_range_mm"]})
                    q = list(home)
            total = 0.0
            all_ok = True
            for phase in ("pick", "place"):
                for nm, s in t[phase]["stages"].items():
                    if not s.get("ok") or not s.get("q_deg"):
                        continue
                    r = sim.check_segment(arm, q, s["q_deg"], waist, "%s.%s" % (phase, nm))
                    good = (r["safety_violations"] == 0 and r["cvol_blocks"] == 0 and r["vel_ok"])
                    total += r["duration_s"]
                    segs.append({"name": "%s.%s" % (phase, nm), "ok": good,
                                 "dur": r["duration_s"], "dq": r["max_joint_delta_deg"],
                                 "z": r["z_range_mm"], "detour": r.get("detour_ratio"),
                                 "safety": r["safety_violations"], "cvol": r["cvol_blocks"]})
                    if not good:
                        all_ok = False
                    q = s["q_deg"]
            sim_out.append({"idx": t["idx"], "cls": t["cls"], "arm": arm,
                            "segs": segs, "total_s": round(total, 2), "ok": all_ok})

        with LOCK:
            STATE["robot"] = st
            STATE["detections"] = objs
            STATE["plan"] = plan
            STATE["sim"] = sim_out
            STATE["grasp_width"] = check_grasp_width()
            STATE["table_z_mm"] = tz
            STATE["cvol_summary"] = cvol.summary() if cvol is not None else None
            STATE["last_update"] = time.time()
            STATE["history"].append({"ts": time.time(),
                                     "tasks": plan["summary"]["total"],
                                     "ok": plan["summary"]["ok"]})
            STATE["history"] = STATE["history"][-20:]
    except Exception as e:
        with LOCK:
            STATE["error"] = "%s: %s" % (type(e).__name__, str(e))
            STATE["trace"] = traceback.format_exc()[-1500:]
    finally:
        with LOCK:
            STATE["busy"] = False


# ---------------------------------------------------------------------------
# HTTP
# ---------------------------------------------------------------------------
PAGE = r"""<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<title>ATOM-W 抓取工作台</title>
<style>
*{box-sizing:border-box}
body{margin:0;font-family:system-ui,-apple-system,"Segoe UI",sans-serif;
     background:#0d1117;color:#c9d1d9;font-size:13px}
header{background:#161b22;border-bottom:1px solid #30363d;padding:10px 16px;
       display:flex;align-items:center;gap:14px;position:sticky;top:0;z-index:10}
h1{font-size:15px;margin:0;font-weight:600;color:#e6edf3}
.badge{padding:2px 8px;border-radius:10px;font-size:11px;font-weight:600}
.lock{background:#3d1f1f;color:#f85149;border:1px solid #6e2b2b}
.ok{background:#133019;color:#3fb950;border:1px solid #1f6f34}
.warn{background:#3a2d10;color:#d29922;border:1px solid #6b5015}
.err{background:#3d1f1f;color:#f85149;border:1px solid #6e2b2b}
button{background:#21262d;color:#c9d1d9;border:1px solid #30363d;
       padding:6px 14px;border-radius:6px;cursor:pointer;font-size:13px}
button:hover{background:#30363d}
button:disabled{opacity:.5;cursor:not-allowed}
.grid{display:grid;grid-template-columns:340px 1fr;gap:14px;padding:14px}
.card{background:#161b22;border:1px solid #30363d;border-radius:8px;padding:12px;margin-bottom:12px}
.card h2{font-size:13px;margin:0 0 10px;color:#e6edf3;font-weight:600;
         border-bottom:1px solid #21262d;padding-bottom:6px}
.kv{display:flex;justify-content:space-between;padding:3px 0;font-size:12px}
.kv span:first-child{color:#8b949e}
.kv span:last-child{font-family:ui-monospace,Consolas,monospace;color:#e6edf3}
table{width:100%;border-collapse:collapse;font-size:12px}
th{text-align:left;color:#8b949e;font-weight:500;padding:5px 6px;
   border-bottom:1px solid #30363d;font-size:11px}
td{padding:4px 6px;border-bottom:1px solid #21262d;
   font-family:ui-monospace,Consolas,monospace}
tr:last-child td{border-bottom:none}
.hand{color:#d2a8ff}  .arm{color:#79c0ff}
.tag{padding:1px 6px;border-radius:4px;font-size:10px;font-weight:600}
pre{background:#0d1117;border:1px solid #21262d;border-radius:6px;
    padding:10px;overflow:auto;font-size:11px;max-height:340px;margin:0}
.mono{font-family:ui-monospace,Consolas,monospace}
#status{font-size:11px;color:#8b949e}
.spin{display:inline-block;width:12px;height:12px;border:2px solid #30363d;
      border-top-color:#58a6ff;border-radius:50%;animation:s .8s linear infinite}
@keyframes s{to{transform:rotate(360deg)}}
.dim{color:#6e7681}
</style></head><body>
<header>
  <h1>ATOM-W 抓取工作台</h1>
  <span class="badge lock">只读模式 · 不下发指令</span>
  <span id="fsm" class="badge">FSM ?</span>
  <button id="btn" onclick="runAnalyze()">分析当前画面</button>
  <button id="btnf" onclick="runAnalyzeFile()">分析固定帧(上次采集)</button>
  <button onclick="location.reload()">刷新</button>
  <span id="status">就绪</span>
</header>
<div class="grid">
  <div>
    <div class="card"><h2>机器人状态</h2><div id="robot"><span class="dim">读取中…</span></div></div>
    <div class="card"><h2>分拣规则</h2><div id="rules"></div></div>
    <div class="card"><h2>夹持校验</h2><div id="gw"></div></div>
  </div>
  <div>
    <div class="card"><h2>检测结果</h2><div id="dets"><span class="dim">点「分析当前画面」</span></div></div>
    <div class="card"><h2>任务计划</h2><div id="tasks"></div></div>
    <div class="card"><h2>动作时序（臂 + 手）</h2><div id="seq"></div></div>
    <div class="card"><h2>轨迹仿真</h2><div id="sim"></div></div>
  </div>
</div>
<script>
function kv(k,v,cls){return `<div class="kv"><span>${k}</span><span class="${cls||''}">${v}</span></div>`;}

async function tick(){
  try{
    const r = await fetch('/api/status');
    const j = await r.json();
    if(j.ok){
      const f = j.fsm;
      const el = document.getElementById('fsm');
      el.textContent = 'FSM ' + f;
      el.className = 'badge ' + (f===2?'warn':(f===1?'ok':'err'));
      let h = '';
      if(j.power){
        const pv = j.power.weak_V;
        h += kv('电源', pv.toFixed(1)+' V', pv>45?'ok':'err');
        h += kv('电源错误', j.power.err===0?'无':j.power.err, j.power.err===0?'ok':'err');
      }
      h += kv('升降高度', (j.hips_height_mm||0).toFixed(1)+' mm');
      h += kv('腰', (j.waist_deg||0).toFixed(2)+' °');
      h += kv('头 yaw/pitch', (j.head_deg||[0,0]).map(v=>v.toFixed(1)).join(' / ')+' °');
      h += kv('上肢控制权', j.upper_control?'PC2 持有':'PC1 持有', j.upper_control?'warn':'');
      if(j.nodes){
        for(const [k,v] of Object.entries(j.nodes)){
          const en = v.enabled+'/'+v.total;
          const bad = v.enabled!==v.total || (v.limit_err&&v.limit_err.length);
          h += kv(k+' 使能', en + (v.limit_err&&v.limit_err.length?(' ⚠'+JSON.stringify(v.limit_err)):''),
                  bad?'err':'ok');
        }
      }
      h += '<div style="margin-top:8px;border-top:1px solid #21262d;padding-top:6px"></div>';
      h += kv('左臂 °', (j.left_arm_deg||[]).map(v=>v.toFixed(1)).join(', '));
      h += kv('右臂 °', (j.right_arm_deg||[]).map(v=>v.toFixed(1)).join(', '));
      document.getElementById('robot').innerHTML = h;
    }else{
      document.getElementById('robot').innerHTML =
        '<span class="err">'+ (j.error||'读取失败') +'</span>';
    }
  }catch(e){}
}

const FIXED = {
  rgb: "/home/dobotpc2/pipeline_test/live2_rgb.png",
  depth: "/home/dobotpc2/pipeline_test/live2_depth_m.npy"
};

async function runAnalyzeFile(){
  const b = document.getElementById('btnf');
  b.disabled = true;
  document.getElementById('status').innerHTML = '<span class="spin"></span> 分析固定帧…';
  try{
    const r = await fetch('/api/analyze_file',{method:'POST',
      headers:{'Content-Type':'application/json'},
      body: JSON.stringify(FIXED)});
    const j = await r.json();
    if(j.error){
      document.getElementById('status').innerHTML='<span class="err">'+j.error+'</span>';
    }else{
      document.getElementById('status').textContent =
        '固定帧完成 ' + new Date().toLocaleTimeString();
      render(j);
    }
  }catch(e){
    document.getElementById('status').innerHTML='<span class="err">'+e+'</span>';
  }
  b.disabled=false;
}

async function runAnalyze(){
  const b = document.getElementById('btn');
  b.disabled = true;
  document.getElementById('status').innerHTML = '<span class="spin"></span> 采图分析中…';
  try{
    const r = await fetch('/api/analyze',{method:'POST'});
    const j = await r.json();
    if(j.error){
      document.getElementById('status').innerHTML='<span class="err">'+j.error+'</span>';
    }else{
      document.getElementById('status').textContent = '完成 ' + new Date().toLocaleTimeString();
      render(j);
    }
  }catch(e){
    document.getElementById('status').innerHTML='<span class="err">'+e+'</span>';
  }
  b.disabled=false;
}

function render(j){
  // 采集稳定性提示（实时模式才有）
  const cap = j.capture;
  let capHtml = '';
  if(cap){
    const okc = cap.stable;
    capHtml = `<div class="card" style="margin-bottom:12px;border-color:${okc?'#1f6f34':'#6b5015'}">
      <h2 style="border:none;margin:0 0 6px">采集对齐</h2>` +
      kv('帧-位姿漂移', cap.drift_deg.toFixed(3)+' °', okc?'ok':'warn') +
      kv('采集时窗', (cap.ts_span_s||0).toFixed(3)+' s') +
      kv('重试次数', cap.tries, cap.tries>1?'warn':'ok') +
      (cap.warn?`<div class="warn" style="padding:6px;border-radius:4px;margin-top:6px;font-size:11px">${cap.warn}</div>`:'') +
      `</div>`;
  }
  document.getElementById('rules').innerHTML = capHtml +
    Object.entries(j.plan.rules).map(([k,v])=>kv(k,'→ '+v)).join('');

  // 若采集不稳定，在状态栏标红
  if(cap && !cap.stable){
    document.getElementById('status').innerHTML =
      '<span class="err">采集期间头部在动，坐标不可信</span>';
  }

  const gw = j.grasp_width;
  document.getElementById('gw').innerHTML = gw ?
    kv('瓶径', gw.bottle_diameter_mm+' mm') +
    kv('预设收拢行程', gw.travel_mm+' mm') +
    kv('理想行程', gw.ideal_travel_mm+' mm') +
    kv('比例', gw.ratio, gw.ok?'ok':'warn') +
    (gw.note?`<div class="warn" style="padding:6px;border-radius:4px;margin-top:6px;font-size:11px">${gw.note}</div>`:'') : '';

  let dh = '<table><tr><th>类别</th><th>置信度</th><th>基座坐标 mm</th><th>处理</th></tr>';
  for(const o of j.detections){
    const isRule = j.plan.rules[o.cls];
    const act = o.in_basket ? '已入篮，跳过' :
                 (isRule ? ('→ '+j.plan.rules[o.cls]) : '忽略');
    const p = o.base_xyz_mm ? o.base_xyz_mm.map(v=>v.toFixed(0)).join(', ') : '—';
    dh += `<tr><td>${o.cls}</td><td>${o.conf.toFixed(2)}</td><td>${p}</td>
           <td class="${isRule?'arm':'dim'}">${act}</td></tr>`;
  }
  document.getElementById('dets').innerHTML = dh+'</table>';

  let th = '';
  if(!j.plan.tasks.length) th = '<span class="dim">无可执行目标</span>';
  for(const t of j.plan.tasks){
    const st = t.ok?'<span class="badge ok">可执行</span>':'<span class="badge err">不可行</span>';
    th += `<div style="margin-bottom:12px;padding-bottom:10px;border-bottom:1px solid #21262d">
      <div style="margin-bottom:6px"><b>#${t.idx} ${t.cls}</b> → ${t.dest} ${st}</div>`;
    th += kv('抓取臂', t.arm) + kv('策略', t.strategy||'—');
    th += kv('抓取点', (t.pick_xyz||[]).join(', ')+' mm');
    th += kv('投放点', (t.drop_xyz||[]).join(', ')+' mm');
    const dm = t.place && t.place.drop_margin;
    if(dm) th += kv('投放余量', dm.margin_mm+' mm', dm.ok?'ok':'warn');
    const gr = t.pick && t.pick.grasp_rpy_deg;
    if(gr) th += kv('掌心朝向 rpy', gr.join(', ')+' °');
    const rt = t.ready_transition;
    if(rt && rt.total_split_segments)
      th += kv('预备位过渡', rt.total_split_segments+' 段，起点 TCP z='+rt.start_tcp_z_mm+'mm');
    if(!t.ok && t.reason)
      th += `<div class="err" style="margin-top:6px;font-size:11px">${t.reason}</div>`;
    th += '</div>';
  }
  document.getElementById('tasks').innerHTML = th;

  let sh = '';
  for(const t of j.plan.tasks){
    const seq = t.sequence || [];
    if(!seq.length){ sh += `<div class="dim">任务 #${t.idx} 无动作序列</div>`; continue; }
    sh += `<div style="margin-bottom:10px"><b>#${t.idx} ${t.cls}</b>（${seq.length} 步）</div>`;
    sh += '<table><tr><th>#</th><th>类型</th><th>动作</th><th>目标</th><th>时长</th></tr>';
    seq.forEach((a,i)=>{
      if(a.type==='hand'){
        const mark = (a.action==='grasp'||a.action==='release') ? ' ★' : '';
        sh += `<tr><td>${i+1}</td><td class="hand">手</td>
               <td class="hand">${a.action}${mark}</td>
               <td class="mono">${a.q6_rad.map(v=>v.toFixed(2)).join(' ')}</td>
               <td>${a.duration_s.toFixed(2)}s</td></tr>`;
      }else{
        sh += `<tr><td>${i+1}</td><td class="arm">臂</td>
               <td class="arm">${a.stage}</td>
               <td class="mono">${(a.pose||[]).slice(0,3).join(', ')}</td>
               <td class="dim">—</td></tr>`;
      }
    });
    sh += '</table>';
  }
  document.getElementById('seq').innerHTML = sh || '<span class="dim">—</span>';

  let mh = '';
  for(const s of j.sim){
    mh += `<div style="margin-bottom:10px"><b>#${s.idx} ${s.cls}</b> ${s.arm}
           <span class="badge ${s.ok?'ok':'err'}">${s.ok?'安全通过':'存在问题'}</span>
           <span class="dim">合计 ${s.total_s}s</span></div>`;
    mh += '<table><tr><th>阶段</th><th>结果</th><th>Δq</th><th>耗时</th><th>Z范围</th><th>绕行</th></tr>';
    for(const g of s.segs){
      mh += `<tr><td>${g.name}</td>
        <td class="${g.ok?'ok':'err'}">${g.ok?'OK':'BAD'}</td>
        <td>${g.dq.toFixed(1)}°</td><td>${g.dur.toFixed(2)}s</td>
        <td>${(g.z||[]).map(v=>v.toFixed(0)).join('~')}</td>
        <td>${g.detour?('x'+g.detour.toFixed(2)):'—'}</td></tr>`;
    }
    mh += '</table>';
  }
  document.getElementById('sim').innerHTML = mh || '<span class="dim">—</span>';

  if(j.plan.summary){
    document.getElementById('status').textContent =
      `目标 ${j.plan.targets_found} · 任务 ${j.plan.summary.total} · 可执行 ${j.plan.summary.ok}`;
  }
}

setInterval(tick, 1000); tick();
</script></body></html>
"""


def make_handler():
    from http.server import BaseHTTPRequestHandler

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, ctype, body):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path in ("/", "/index.html"):
                self._send(200, "text/html; charset=utf-8", PAGE.encode("utf-8"))
            elif self.path == "/api/status":
                self._send(200, "application/json",
                           json.dumps(read_status(), ensure_ascii=False).encode())
            elif self.path == "/api/state":
                with LOCK:
                    snap = dict(STATE)
                self._send(200, "application/json",
                           json.dumps(snap, ensure_ascii=False, default=str).encode())
            else:
                self._send(404, "text/plain", b"not found")

        def do_POST(self):
            body_len = int(self.headers.get("Content-Length", 0) or 0)
            body = self.rfile.read(body_len) if body_len else b""
            if self.path == "/api/analyze_file":
                try:
                    req = json.loads(body.decode() or "{}")
                    analyze(use_live_camera=False,
                            image=req["rgb"], depth=req["depth"])
                except Exception as e:
                    with LOCK:
                        STATE["error"] = "%s: %s" % (type(e).__name__, e)
                with LOCK:
                    out = {"error": STATE["error"], "trace": STATE.get("trace", ""),
                           "detections": STATE["detections"], "plan": STATE["plan"],
                           "sim": STATE["sim"], "grasp_width": STATE.get("grasp_width"),
                           "table_z_mm": STATE.get("table_z_mm"),
                           "cvol": STATE.get("cvol_summary")}
                self._send(200, "application/json",
                           json.dumps(out, ensure_ascii=False, default=str).encode())
                return
            if self.path == "/api/analyze":
                analyze(use_live_camera=True)
                with LOCK:
                    out = {
                        "error": STATE["error"],
                        "trace": STATE.get("trace", ""),
                        "detections": STATE["detections"],
                        "plan": STATE["plan"],
                        "sim": STATE["sim"],
                        "grasp_width": STATE.get("grasp_width"),
                        "table_z_mm": STATE.get("table_z_mm"),
                        "cvol": STATE.get("cvol_summary"),
                        "capture": STATE.get("capture"),
                    }
                self._send(200, "application/json",
                           json.dumps(out, ensure_ascii=False, default=str).encode())
            else:
                self._send(404, "text/plain", b"not found")

    return H


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8899)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--analyze-file", nargs=2, metavar=("RGB", "DEPTH"),
                    help="离线分析指定图像对，不起服务")
    args = ap.parse_args()

    assert ALLOW_MOTION is False, "工作台只读，ALLOW_MOTION 必须为 False"

    if args.analyze_file:
        rgb, dep = args.analyze_file
        analyze(use_live_camera=False, image=rgb, depth=dep)
        with LOCK:
            print(json.dumps({"error": STATE["error"], "plan": STATE["plan"],
                              "sim": STATE["sim"]}, ensure_ascii=False,
                             indent=2, default=str)[:4000])
        return

    from http.server import ThreadingHTTPServer
    Handler = make_handler()
    srv = ThreadingHTTPServer((args.host, args.port), Handler)
    print("=" * 60)
    print("ATOM-W 抓取工作台（只读）")
    print("  打开: http://%s:%d" % (
        "192.168.8.13" if args.host == "0.0.0.0" else args.host, args.port))
    print("  本机: http://127.0.0.1:%d" % args.port)
    print("  硬锁: ALLOW_MOTION=%s（含手部在内，绝不下发）" % ALLOW_MOTION)
    print("=" * 60)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\n已停止")


if __name__ == "__main__":
    main()
