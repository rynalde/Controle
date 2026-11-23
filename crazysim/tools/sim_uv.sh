#!/usr/bin/env bash
# Voa o LQR (src/lqr_trajetoria.py) no CrazySim COM A JANELA 3D do MuJoCo, com ou sem Docker.
#
# No Docker do repositório (recomendado; usa o CrazySim já compilado na imagem):
#   docker compose up -d && docker compose exec dev bash tools/sim_uv.sh todos
# Sem Docker (monta tudo com uv em ~/.cache/crazysim-uv na primeira vez):
#   bash tools/sim_uv.sh todos
#
# Uso (na pasta crazysim do repositório, dentro ou fora do contêiner):
#   bash tools/sim_uv.sh todos            # tudo: 5 trajetórias + 5 perturbações, e o resumo no fim
#   bash tools/sim_uv.sh trajetorias      # hover, degrau, circulo, oito, waypoints
#   bash tools/sim_uv.sh perturbacoes     # empurrao_y, empurrao_z, vento, massa, turbulencia
#   bash tools/sim_uv.sh oito vento       # só os testes escolhidos, na ordem dada
#   SEM_JANELA=1 bash tools/sim_uv.sh todos    # os mesmos voos, sem abrir a janela
#
# Testes:
#   hover degrau circulo oito waypoints   trajetórias (6 s de hover; o resto como no documento)
#   empurrao_y    hover; 2 s depois, força de 0,06 N para a esquerda (+y) por 0,3 s
#   empurrao_z    hover; 2 s depois, força de 0,15 N para baixo por 0,2 s
#   vento         hover; 2 s depois, liga um vento constante de 2 m/s para a frente (+x)
#   massa         hover com o drone 10 % mais pesado do que o controle supõe
#   turbulencia   oito com turbulência moderada (Dryden) do início ao fim
#
# Resultados em out/sim_uv/<teste>/ (log do voo, CSV, poses verdadeiras) e, no fim, uma tabela
# com erro, desvio máximo e tempo de recuperação, mais out/sim_uv/perturbacoes.png.
#
# Fora do Docker, na primeira vez o script monta tudo em ~/.cache/crazysim-uv (uns 5 minutos):
#   1. baixa o CrazySim nos mesmos commits do infra/docker/Dockerfile;
#   2. aplica só os patches de infra/docker/crazysim-patches;
#   3. compila o firmware de simulação (cf2) — SITL apenas, nunca grave num Crazyflie real;
#   4. cria um Python 3.10 com as versões de infra/docker/requirements.txt.
# As perturbações usam tools/crazysim_com_perturbacao.py: o crazysim.py do CrazySim com dois
# acréscimos (aplica a perturbação pedida e grava as poses a 60 Hz); a física é a mesma.
# Fora do Docker precisa de: git, gcc, make, uv e OpenGL (para a janela). Ctrl-C encerra tudo.
# Sem janela no Docker? Veja a tabela de problemas do README (xhost +si:localuser:$USER).
set -eo pipefail

REPO=$(cd "$(dirname "$0")/.." && pwd)                       # pasta crazysim do repositório
DEST=${CRAZYSIM_UV_DIR:-$HOME/.cache/crazysim-uv}
CRAZYSIM_COMMIT=3ec8b55da4bff887da542a9f314da825460e65be     # igual ao Dockerfile
FW=$DEST/CrazySim/crazyflie-firmware
SIMDIR=$FW/tools/crazyflie-simulation/simulator_files/mujoco
PY=$DEST/venv310/bin/python
SAIDA=$REPO/out/sim_uv
NO_DOCKER=
if [ -f /.dockerenv ] && [ -n "${CRAZYSIM_DIR:-}" ]; then   # dentro do contêiner do repositório
  NO_DOCKER=1
  FW=$CRAZYSIM_DIR                                           # /opt/CrazySim/crazyflie-firmware
  SIMDIR=$FW/tools/crazyflie-simulation/simulator_files/mujoco
  PY=python3
fi

TRAJETORIAS="hover degrau circulo oito waypoints"
PERTURBACOES="empurrao_y empurrao_z vento massa turbulencia"
case "${1:-todos}" in
  todos)        TESTES="$TRAJETORIAS $PERTURBACOES" ;;
  trajetorias)  TESTES=$TRAJETORIAS ;;
  perturbacoes) TESTES=$PERTURBACOES ;;
  *)            TESTES="$*" ;;
esac

passo() { echo -e "\n== $* =="; }

# ---------------------------------------------------------------- 1-2. código-fonte + patches
if [ -z "$NO_DOCKER" ] && [ ! -f "$SIMDIR/crazysim.py" ]; then
  passo "Baixando o CrazySim (commit ${CRAZYSIM_COMMIT:0:7})"
  rm -rf "$DEST/CrazySim"; mkdir -p "$DEST"
  git init -q "$DEST/CrazySim"; cd "$DEST/CrazySim"
  git remote add origin https://github.com/gtfactslab/CrazySim.git
  git fetch -q --depth 1 origin $CRAZYSIM_COMMIT && git checkout -q FETCH_HEAD
  git submodule update --init --depth 1 crazyflie-firmware
  cd crazyflie-firmware
  # Só os submódulos que a compilação SITL usa (o CMSIS completo tem vários GB e não é necessário).
  git submodule update --init --depth 1 vendor/FreeRTOS vendor/libdw1000 tools/crazyflie-simulation
  git -C tools/crazyflie-simulation submodule update --init --depth 1 simulator_files/mujoco/drone-models
  passo "Aplicando os patches do repositório"
  git -C tools/crazyflie-simulation apply "$REPO"/infra/docker/crazysim-patches/*.patch
fi
cp "$REPO/tools/crazysim_com_perturbacao.py" "$SIMDIR/"   # precisa ficar ao lado do crazysim.py

# ---------------------------------------------------------------- 4. Python (antes do cmake, que vem daqui)
if [ -z "$NO_DOCKER" ] && [ ! -x "$PY" ]; then
  passo "Criando o Python 3.10 com as versões do repositório"
  uv venv -q --python 3.10 "$DEST/venv310"
  uv pip install -q --python "$PY" -r "$REPO/infra/docker/requirements.txt" cmake matplotlib
  uv pip install -q --python "$PY" --no-deps cflib==0.1.34
fi

# ---------------------------------------------------------------- 3. firmware SITL
if [ -z "$NO_DOCKER" ] && [ ! -x "$FW/sitl_make/build/cf2" ]; then
  passo "Compilando o firmware de simulação (cf2)"
  rm -rf "$FW/sitl_make/build"; mkdir -p "$FW/sitl_make/build"; cd "$FW/sitl_make/build"
  # O GCC 14 ou mais novo trata como erro o que o firmware SITL tem como aviso (funções sem protótipo).
  CFLAGS="${CFLAGS:-} -Wno-error=implicit-function-declaration -Wno-error=int-conversion -Wno-error=incompatible-pointer-types" \
    PATH="$DEST/venv310/bin:$PATH" cmake .. > cmake.log
  make -j"$(nproc)" cf2 > make.log
fi

# ---------------------------------------------------------------- um voo
# voar <teste> <trajetoria> <duracao_hover> '<json da perturbação ou vazio>' <atraso_s> [args do simulador]
voar() {
  local teste=$1 traj=$2 dur=$3 pert=$4 atraso=$5; shift 5
  local pasta=$SAIDA/$teste janela=--vis
  [ -n "${SEM_JANELA:-}" ] && janela=
  mkdir -p "$pasta"; rm -f "$pasta"/{gatilho.json,poses.npz,voo.csv} 2>/dev/null || true
  passo "Teste '$teste' (trajetória $traj)"
  if pgrep -x cf2 > /dev/null; then
    echo "Já existe um firmware cf2 rodando (outro simulador aberto?). Feche-o antes." >&2; exit 1
  fi
  mkdir -p "$FW/sitl_make/build/0"; cd "$FW/sitl_make/build/0"
  ../cf2 19950 > out.log 2> error.log & local pid_fw=$!
  sleep 1
  CRAZYSIM_POSE_LOG=$pasta/poses.npz CRAZYSIM_PERTURBACAO=$pasta/gatilho.json \
    "$PY" "$SIMDIR/crazysim_com_perturbacao.py" --model-type cf2x_L250 --port 19950 --dt 0.001 \
    --sensor-noise --ground-effect $janela "$@" -- 0,0 > "$pasta/simulador.log" 2>&1 & local pid_sim=$!
  sleep 5
  local pid_gat=
  if [ -n "$pert" ]; then   # dispara a perturbação <atraso> s depois que o LQR assume
    ( until grep -q "Passando o comando" "$pasta/voo.log" 2>/dev/null; do sleep 0.05; done
      sleep "$atraso"; echo "$pert" > "$pasta/gatilho.tmp" && mv "$pasta/gatilho.tmp" "$pasta/gatilho.json"
      echo "   >>> perturbação aplicada: $pert" ) & pid_gat=$!
  fi
  cd "$REPO"
  contar_csv() { { ls out/lqr_"$traj"_*.csv 2>/dev/null || true; } | wc -l; }   # 0 se ainda não houver nenhum
  local antes; antes=$(contar_csv)
  "$PY" -u src/lqr_trajetoria.py --sim --trajetoria "$traj" --duracao "$dur" 2>&1 | tee "$pasta/voo.log" \
    | grep --line-buffered -E "Conectando|Decolando|Em hover|ABORTADO|Devolvendo|c\) CrazySim" || true
  # Fecha tudo: o 1º TERM faz o simulador gravar as poses e sair; o 2º só serve se ele travar.
  [ -n "$pid_gat" ] && { kill "$pid_gat" 2>/dev/null || true; }
  kill -TERM "$pid_sim" 2>/dev/null || true; sleep 2
  kill -TERM "$pid_sim" 2>/dev/null || true; kill "$pid_fw" 2>/dev/null || true
  wait "$pid_sim" "$pid_fw" 2>/dev/null || true
  if [ "$(contar_csv)" -gt "$antes" ]; then
    local novo; novo=$(ls -t out/lqr_"$traj"_*.csv | head -1)
    cp "$novo" "$pasta/voo.csv"
  else
    echo "   (o voo não gravou CSV; veja $pasta/voo.log)"
  fi
}
trap 'pkill -P $$ 2>/dev/null; pkill -x cf2 2>/dev/null' EXIT

for teste in $TESTES; do
  case $teste in
    hover|degrau|circulo|oito|waypoints) voar $teste $teste 6 '' 0 ;;
    empurrao_y)  voar empurrao_y hover 10 '{"tipo":"empurrao","f":[0,0.06,0],"dur":0.3}' 2 ;;
    empurrao_z)  voar empurrao_z hover 10 '{"tipo":"empurrao","f":[0,0,-0.15],"dur":0.2}' 2 ;;
    vento)       voar vento_x hover 12 '{"tipo":"vento","v":[2,0,0]}' 2 ;;
    massa)       voar massa_10 hover 10 '' 0 --mass 0.0351 ;;
    turbulencia) voar turbulencia_oito oito 6 '{"tipo":"vento","v":[0,0,0],"turbulencia":"moderate"}' 0 ;;
    *) echo "Teste desconhecido: $teste (veja a lista no começo deste arquivo)" >&2 ;;
  esac
done

passo "Resumo (posição verdadeira do simulador)"
cd "$REPO" && "$PY" tools/analisar_voos.py "$SAIDA"
