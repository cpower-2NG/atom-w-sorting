#!/bin/bash
# ctrl_hold.py 自测：全部走 rt/upper/cmd_selftest（无人订阅），不碰机器人
set -u
PY=~/miniforge3/envs/Atom/bin/python
cd ~/atom_ctrl
rm -f /tmp/atom_ctrl_hold_selftest.pid /tmp/atom_ctrl_hold_selftest.json

echo "################ Test A: 标称路径 WAIT -> HOLD(8s) -> 退出 ################"
$PY ctrl_hold.py run --test-mode --sim-fsm2-after 6 --sim-hold-s 8 > /tmp/selftest_A.log 2>&1 &
PA=$!
sleep 3
WAIT_S=15 $PY ro_eavesdrop_selftest.py > /tmp/selftest_A_eav.log 2>&1
wait $PA; echo "exit=$?"
cat /tmp/selftest_A.log
echo "---- 旁路监听 ----"; cat /tmp/selftest_A_eav.log
echo "---- 结束后 PID 文件（应不存在）----"; ls /tmp/atom_ctrl_hold_selftest.pid 2>&1

echo
echo "################ Test B: 每 7 个循环注入异常 ################"
$PY ctrl_hold.py run --test-mode --sim-fsm2-after 3 --sim-hold-s 7 --sim-exc-every 7 > /tmp/selftest_B.log 2>&1 &
PB=$!
sleep 3
WAIT_S=11 $PY ro_eavesdrop_selftest.py > /tmp/selftest_B_eav.log 2>&1
wait $PB; echo "exit=$?"
cat /tmp/selftest_B.log
echo "---- 旁路监听 ----"; cat /tmp/selftest_B_eav.log

echo
echo "################ Test C: HOLD 期间 SIGTERM ################"
$PY ctrl_hold.py run --test-mode --sim-fsm2-after 3 --sim-hold-s 600 > /tmp/selftest_C.log 2>&1 &
PC=$!
sleep 10
echo "PID 文件=$(cat /tmp/atom_ctrl_hold_selftest.pid 2>&1)  存活=$(kill -0 $PC 2>/dev/null && echo yes || echo no)"
echo "状态: $(/home/dobotpc2/miniforge3/envs/Atom/bin/python -c "import json;d=json.load(open('/tmp/atom_ctrl_hold_selftest.json'));print(d['phase'],d['frames'],d['rate_hz'],'Hz')")"
kill -TERM $PC
wait $PC; echo "exit=$?"
cat /tmp/selftest_C.log
echo "---- 结束后 PID 文件（应不存在）----"; ls /tmp/atom_ctrl_hold_selftest.pid 2>&1
echo "---- 正式 PID/状态文件未被触碰 ----"; ls -la /tmp/atom_arm_hold.pid /tmp/atom_ctrl_hold.json 2>&1
