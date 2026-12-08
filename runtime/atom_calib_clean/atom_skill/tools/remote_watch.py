# -*- coding: utf-8 -*-
"""READ-ONLY: show the remote-controller buttons as they arrive in `rt/upper/state.wireless_remote`.

Byte layout from the official SDK header `common/joystick.h` (xRockerBtnDataStruct): head[2], then a 16-bit
button word (bit order of the xKeySwitchUnion bit fields), then float sticks.
    byte 2: R1(RB) L1(LB) START SELECT R2(RT) L2(LT) F1 F2
    byte 3: A B X Y UP RIGHT DOWN LEFT
No DDS writer is created. Usage: python -m atom_skill.tools.remote_watch [--seconds 60]
"""
from __future__ import annotations

import argparse
import sys
import time
from typing import List, Optional, Sequence

from .calibrate_a2 import ReadOnlyAtomDDS, fsm_label_ascii

BITS0 = ["R1(RB)", "L1(LB)", "START", "SELECT", "R2(RT)", "L2(LT)", "F1", "F2"]
BITS1 = ["A", "B", "X", "Y", "UP", "RIGHT", "DOWN", "LEFT"]


def decode_buttons(w: Sequence[int]) -> List[str]:
    b0, b1 = int(w[2]), int(w[3])
    return [n for i, n in enumerate(BITS0) if (b0 >> i) & 1] + [n for i, n in enumerate(BITS1) if (b1 >> i) & 1]


def decode_analog(w: Sequence[int]) -> List[float]:
    """xRockerBtnDataStruct floats after the 4 header/button bytes: lx, rx, ry, ly, L2 (per SDK joystick.h)."""
    import struct
    raw = bytes(int(x) & 0xFF for x in w[4:24])
    return list(struct.unpack("<5f", raw)) if len(raw) == 20 else []


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--seconds", type=float, default=60.0)
    p.add_argument("--domain-id", type=int, default=0)
    p.add_argument("--dds-xml", default=None)
    p.add_argument("--idl-pkg", dest="idl_pkg", default=None)
    a = p.parse_args(argv)
    dds = ReadOnlyAtomDDS(domain_id=a.domain_id, dds_xml=a.dds_xml, idl_pkg_dir=a.idl_pkg)
    try:
        t0 = time.time()
        last = None
        n = 0
        print("只读监听遥控器 (rt/upper/state.wireless_remote)，有变化就打印。", flush=True)
        while time.time() - t0 < a.seconds:
            for m in dds._r_up.take(64):
                if m is None:
                    continue
                n += 1
                w = [int(x) & 0xFF for x in m.wireless_remote]
                ana = decode_analog(w)
                key = (tuple(w[:24]), int(m.fsm_id))
                if key != last:
                    last = key
                    btns = decode_buttons(w)
                    ana_s = " ".join(f"{v:+.2f}" for v in ana) if ana and any(abs(v) > 0.01 for v in ana) else ""
                    print(f"[{time.time() - t0:6.1f}s] 按键位={btns if btns else '无'}  模拟量[lx rx ry ly L2]= {ana_s or '-'}  "
                          f"原始[0..7]={w[:8]}  状态机={fsm_label_ascii(m.fsm_id)}", flush=True)
            time.sleep(0.01)
        print(f"结束：{n} 个样本", flush=True)
        return 0
    finally:
        dds.close()


if __name__ == "__main__":
    sys.exit(main())
