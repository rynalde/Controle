#!/usr/bin/env bash
# Uso: voar.sh <trajetoria>  — sobe firmware SITL + CrazySim (sem janela), voa o LQR, grava poses.
set -u
T=$1; CS=/home/claude/cs/CrazySim/crazyflie-firmware; PY=/home/claude/cs/venv310/bin/python
SIM=$CS/tools/crazyflie-simulation/simulator_files/mujoco
OUT=/home/claude/cs/work/out; mkdir -p $OUT
pkill -x cf2; pkill -f crazysim.py; sleep 1
mkdir -p $CS/sitl_make/build/0 && cd $CS/sitl_make/build/0
stdbuf -oL ../cf2 19950 > out.log 2> error.log & CF=$!
sleep 1
CRAZYSIM_POSE_LOG=$OUT/poses_$T.npz $PY -u $SIM/crazysim.py --model-type cf2x_L250 --port 19950 --dt 0.001 \
   --sensor-noise --ground-effect -- 0,0 > $OUT/crazysim_$T.log 2>&1 & SIMPID=$!
sleep 4
cd /home/claude/cs/work && timeout 120 $PY -u src/lqr_trajetoria.py --sim --trajetoria $T > $OUT/voo_$T.log 2>&1
echo "rc voo=$?"
kill -TERM $SIMPID; sleep 3; pkill -9 -f crazysim.py; kill $CF 2>/dev/null; pkill -x cf2
tail -12 $OUT/voo_$T.log; tail -3 $OUT/crazysim_$T.log
