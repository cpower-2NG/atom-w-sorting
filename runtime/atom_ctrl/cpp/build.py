#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""编译 C ABI 热核：cpp/fast_kernels.cpp -> build/fast_kernels.dll|.so

优先用 zig（pip install ziglang 即可，无需系统编译器）；
没有 zig 时自动尝试 g++/clang++。

用法：
    python cpp/build.py
    python cpp/build.py --zig "C:/.../zig.exe"
    ATOM_FAST_KERNELS=cpp/build/fast_kernels.so python plan_task_fast.py --algo cpp ...
"""
from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(HERE, "fast_kernels.cpp")
BUILD = os.path.join(HERE, "build")


def find_zig(explicit=None):
    if explicit:
        return [explicit]
    env = os.environ.get("ZIG")
    if env:
        return [env]
    z = shutil.which("zig")
    if z:
        return [z]
    try:
        import ziglang  # noqa: F401
        return [sys.executable, "-m", "ziglang"]
    except Exception:
        return None


def find_cxx():
    for c in ("g++", "clang++", "c++"):
        p = shutil.which(c)
        if p:
            return [p]
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--zig", default=None)
    ap.add_argument("--target", default=None, help="zig 目标三元组，如 x86_64-linux-gnu")
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    os.makedirs(BUILD, exist_ok=True)
    ext = ".dll" if os.name == "nt" else ".so"
    out = args.out or os.path.join(BUILD, "fast_kernels" + ext)

    zig = find_zig(args.zig)
    if zig:
        cmd = zig + ["c++", "-O3", "-shared", "-fPIC"]
        if args.target:
            cmd += ["-target", args.target]
        cmd += [SRC, "-o", out]
    else:
        cxx = find_cxx()
        if not cxx:
            raise SystemExit("找不到 zig 或 g++/clang++：请先 pip install ziglang")
        cmd = cxx + ["-O3", "-shared", "-fPIC", SRC, "-o", out]
    print("$", " ".join(cmd))
    r = subprocess.run(cmd)
    if r.returncode != 0:
        raise SystemExit("编译失败 rc=%d" % r.returncode)
    print("OK ->", out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
