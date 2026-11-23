#!/usr/bin/env bash
# Uso: voar_pert.sh <rotulo> <trajetoria> <duracao_hover> '<json da perturbação ou "">' <atraso_s> [args extras do crazysim]
# Versão para o seu computador (uv, sem Docker). Sobe firmware SITL + CrazySim (sem janela), voa o LQR e
# depois que o LQR assume o comando.
set -u
R=$1; T=$2; DUR=$3; PERT=$4; ATRASO=$5; shift 5; EXTRA="$*"
CS=$HOME/cs/CrazySim/crazyflie-firmware; PY=$HOME/cs/venv310/bin/python
SIM=$CS/tools/crazyflie-simulation/simulator_files/mujoco
OUT=$HOME/mnt/Controle/crazysim/out/local_uv/$R; mkdir -p $OUT
GAT=$OUT/gatilho.json
pkill -9 -x cf2; pkill -9 -f crazysim_com_gravacao.py; sleep 1
mkdir -p $CS/sitl_make/build/0 && cd $CS/sitl_make/build/0
stdbuf -oL ../cf2 19950 > out.log 2> error.log & CF=$!
sleep 1
CRAZYSIM_POSE_LOG=$OUT/poses.npz CRAZYSIM_PERTURBACAO=$GAT $PY -u $SIM/crazysim_com_gravacao.py --model-type cf2x_L250 --port 19950 \
   --dt 0.001 --sensor-noise --ground-effect $EXTRA -- 0,0 > $OUT/crazysim.log 2>&1 & SIMPID=$!
sleep 4
if [ -n "$PERT" ]; then
  ( until grep -q "Passando o comando" $OUT/voo.log 2>/dev/null; do sleep 0.05; done
    sleep $ATRASO; echo "$PERT" > $GAT.tmp && mv $GAT.tmp $GAT ) &
fi
mkdir -p $HOME/cs/run_$R/src && cp $HOME/mnt/Controle/crazysim/src/lqr_trajetoria.py $HOME/cs/run_$R/src/
cd $HOME/cs/run_$R && timeout 150 $PY -u src/lqr_trajetoria.py --sim --trajetoria $T --duracao $DUR > $OUT/voo.log 2>&1
echo "rc voo=$?"
kill -TERM $SIMPID; sleep 3; pkill -9 -f crazysim_com_gravacao.py; kill $CF 2>/dev/null; pkill -9 -x cf2
cp $HOME/cs/run_$R/out/lqr_${T}_*.csv $OUT/voo.csv 2>/dev/null; cp $HOME/cs/run_$R/out/lqr_${T}.png $OUT/ 2>/dev/null
grep -E "ABORT|c\) CrazySim" $OUT/voo.log; grep perturba $OUT/crazysim.log
