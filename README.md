# Crazyflie 2.1 por espaço de estados (LCP/UFMA)

O repositório gira em torno do voo do Crazyflie em `flight/`; o resto é conhecimento em `knowledge/`.

```
flight/                     voo seguro: rádio + Lighthouse, CrazySim (--sim), formação, painel Rust (panel/)
  sim/                      CrazySim, Lighthouse simulado, patches do firmware SITL, modelo 3D
knowledge/                  bundle OKF v0.2
  daily/                    relatórios diários
  flights/                  logs de voo versionados (raw/AAAA-MM-DD/)
  data/                     dados citados nos relatórios
  documents/                documentos LaTeX (trajectory, formation, control-theory)
  notebook/                 caderno de estudos Next.js (só formação)
  levitator/                bancada do levitador, firmware, gêmeo digital, seções do caderno
  plans/                    planejamento
  references/               índices e scripts (scripts/trajectory/)
```

## Como rodar

```bash
uv sync
uv run python -m flight verificar                  # pré-voo (sem --sim usa o drone real)
uv run python -m flight voar --sim                  # hover no CrazySim
uv run python -m flight formacao --sim --n 3       # formação
cargo run --release --manifest-path flight/panel/Cargo.toml -- --sim
npm --prefix knowledge/notebook run dev            # caderno
cd knowledge/documents/trajectory && latexmk -xelatex -outdir=/tmp/build_trajetoria main.tex
```

Os logs de voo ficam em `out/` (local, ignorado pelo git); os logs já guardados no bundle estão em `knowledge/flights/`. Há mais detalhes em `flight/README.md` e `AGENTS.md`.
