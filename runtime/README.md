# runtime

这个目录按 **PC2 真实路径** 组织，部署后直接运行：

```
runtime/atom_ctrl       ->  ~/atom_ctrl
runtime/atom_sorting    ->  ~/atom_sorting
runtime/atom_calib_clean->  ~/atom_calib_clean
runtime/vision_test     ->  ~/vision_test
runtime/atom-w-p2       ->  ~/atom-w-p2
runtime/atom-w-p2*.urdf ->  ~/
```

不要在这里直接 `python plan_task.py` 跑真机任务：脚本里的默认路径是 `~/atom_ctrl`、`~/atom_sorting`、`~/atom_calib_clean`，仓库目录不是这些路径。正确方式是：

```bash
bash scripts/deploy_to_pc2.sh
ssh dobot-pc2 '~/miniforge3/envs/Atom/bin/python ~/atom_ctrl/plan_task.py ...'
```

离线复现可以设：

```bash
export ATOM_ROOT=<repo>/runtime/atom_sorting
export ATOM_SDK_CFG=<repo>/config
python runtime/atom_ctrl/plan_task.py --offline --capture-dir <abs capture> --out /tmp/plan
```

（YOLO 权重路径是 `~/vision_test/models/best_atomw_v3.pt`；Windows 本地离线需把权重放到 `%USERPROFILE%\\vision_test\\models\\`，或直接在 PC2 上跑。）

子目录说明：

- `atom_ctrl/docs/`：PC2 上的五份交接文档。
- `atom_ctrl/cpp/`：C++ IK 热核源码/构建；`fast/cpp_ik.py` 从 `atom_ctrl/cpp/build/` 找库。
- `atom_ctrl/legacy/`：`--algo legacy` 的回退快照。
- `atom_ctrl/bin/`：`run_single.sh` / `run_dual.sh` 现场一条龙脚本。
- `atom_ctrl/selfcheck.sh`：PC2 离线自检。
