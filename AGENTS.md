# Controle: Crazyflie flight, state-space control, levitator as study bench

Internship project (IFMA / LCP-UFMA). Workflow: **daily reports → article**.

The repository revolves around the Crazyflie flight in `flight/`; the rest is knowledge in `knowledge/`. Folder names are English; code identifiers may stay Portuguese.

## Scope

- **Official work:** the signed internship plan. Cooperative formation control with Crazyflie 2.X and Lighthouse at LCP/UFMA, 2026-10-22 to 2026-12-18.
- **Core of the fortnight (due 2026-11-20):** the supervisor's handwritten sheet.
  1. State-space control: pole placement, DLQT, on-line DLQT, on the levitator and the drone.
  2. Nonlinear model of the drone, to evaluate controllers.
  3. Linear model of the drone, for the DLQT design.
  4. Courses: Digital Control, Nonlinear Systems, PDA-CM.
- **Study material only:** the pneumatic levitator and its Phase 1 to 3 documents (bench to rehearse each method before the drone). Fixing those documents and PID tuning are not deliverables.
- **Acronyms:** DLQR/DLQT = Discrete Linear Quadratic Regulator/Tracker. On-line = controller computed during operation. PDA = Programação Dinâmica Aproximada. The "CM" in PDA-CM is not confirmed.
- Tie every piece of work to an item of the sheet; keep out-of-scope material out of the documentation.

| Path | What it is |
|---|---|
| `flight/` | Code of the signed internship plan: safe hover of the Crazyflie by radio + Lighthouse, or CrazySim with simulated Lighthouse (`--sim`; map and logs in `out/voo_sim/`). `uv run python -m flight {geometria,conferir,verificar,voar,formacao,ponte} [--sim] [--drone cf3]`. `config.toml` (drones, limits), `mapa_sala.yaml` (room map), `drone.py`, `mapa.py` (Bitcraze geometry procedure via cflib, write + read-back, tape check), `checagens.py` (pre-flight), `voo.py` (firmware hover, envelope, landing), `formacao.py` (2-3 drone formation, onboard position control, CLI via `formacao --sim --n 3`, radio via panel), `enlace.py` (per-drone link: its USB cable if plugged in, several at once, else Crazyradio), `ponte.py` (JSON-lines bridge owning up to 3 drones, `python -m flight ponte [--sim]`), `panel/` (Rust GPUI panel for the 3 drones over the bridge, 3D map with the Menagerie cf2 model, formation flight strip, room-map window (`janela_mapa.rs`: geometry, tape check, map copy); `cargo run --release --manifest-path flight/panel/Cargo.toml -- [--sim|--demo] [--formacao circulo]`; contract in `panel/PROTOCOLO.md`). See `flight/README.md`. |
| `flight/sim/` | CrazySim and simulated Lighthouse, formerly `simulador/`. `modelo.py`: parameters (mass, KF, mixer), model, LQR, trajectories; `malha_externa.py`: outer loop, unit conversions for the cflib setpoint; `crazysim.py`: CrazySim as a library, `Simulador` for N drones (`lighthouse=True`: simulated stations, `colocar` places a drone), `SimuladorEmProcesso` (one physics process per drone, keeps real time; `visor=True` opens `visor.py`, a MuJoCo window fed by shared memory) and `Ligacao` (cflib); `lighthouse.py` + `lighthouse_sala.yaml`: simulated Lighthouse V2 stations (sweep angles from the true pose); `lighthouse.patch`: Lighthouse deck and file-backed flash in the SITL firmware, applied by `instalar()` on every platform; `macos/`: patches that `instalar()` applies on macOS (FreeRTOS V11.1.0, Mach-O sections, mjpython; `mujoco==3.10.0`, last Intel-Mac wheel); `models/`: MuJoCo Menagerie Crazyflie 2. |
| `knowledge/` | The single Open Knowledge Format (OKF) v0.2 bundle: daily reports (`daily/`), versioned flight logs (`flights/`), documents (`documents/`), data cited by reports (`data/`), study notebook (`notebook/`), levitator material (`levitator/`), plans (`plans/`), indexes and trajectory scripts (`references/`). |
| `knowledge/documents/trajectory/` | The LaTeX trajectory-control document, figures and slides (`slides/`). Compiled PDFs are removed (regenerate with `latexmk -outdir` outside the repo). |
| `knowledge/references/scripts/trajectory/` | Former `simulador/` GUI and analyses: `modelo` imports, `analises.py`: phases 1 to 6, `planta_mujoco.py`: MuJoCo tests, `app.py`: GUI. Figures go to `knowledge/documents/trajectory/figures/`. |
| `knowledge/notebook/` | Next.js study notebook (formation only). Read `knowledge/notebook/AGENTS.md` before touching it. |
| `knowledge/levitator/` | Bench data of 2026-11-10 (`data/`), PID firmware (`firmware/levitator_pid`), plot script (`uv run knowledge/levitator/plot_levitador_serial.py --arquivo <csv>`), `verificacao_levitador.py`, digital twin `twin/` (Rust, GPUI, MuJoCo via C shim on the `.venv` libmujoco; `cargo run --release --manifest-path knowledge/levitator/twin/Cargo.toml [log.csv]`). Twin code: `logica.rs` state, `interface.rs` widgets, `vistas.rs` the Simulação / Arduino / Arquivo views, `cena.rs` drawing. |
| `knowledge/plans/` | `PLANO_Q2_Levitador_Crazyflie.md`, `TODO_caderno.md`. Planning documents. Reference only. |
| `artigo/` | LaTeX article, written only from `stable` reports. Absent until the first one. |

`MEIA/` and `MUJOCO_LOG.TXT` were removed. The pre-restructuring state is in commit `2825615` and branch `backup-antes-reestruturacao-2026-12-16`. The 2026-11-23 cleanup is on branch `backup-antes-da-limpeza-2026-11-23`; the modelling document and pre-`flight/sim/` scripts are in commit `1482a06`. A report source pointing at removed code links there on GitHub.

## OKF bundle (`knowledge/`)

Spec: <https://github.com/GoogleCloudPlatform/open-knowledge-format/blob/main/SPEC.md>

```
knowledge/
  index.md               root index, carries okf_version
  log.md                 update log, newest first
  daily/                 index.md + AAAA-MM-DD.md, one report per working day
  flights/               versioned raw flight logs (raw/AAAA-MM-DD/, incidents, map checks)
  data/                  flight data cited by reports (no code)
  documents/             LaTeX documents (formation, trajectory, control-theory)
  notebook/              Next.js study notebook
  levitator/             levitator bench, twin, firmware, notebook sections
  plans/                 planning documents
  references/index.md    links the per-type indexes (notebooks, plans, scripts, datasets)
```

### Daily report

File `knowledge/daily/AAAA-MM-DD.md`. Body in Portuguese, headings in order: `# Feito`, `# Resultados`, `# Pendências e dúvidas`, `# Próximo dia`.

```yaml
type: Relatório Diário
title: Relatório de DD/MM/AAAA
description: <one sentence>
tags: [<tag>, ...]
status: draft
date: AAAA-MM-DD                     # day covered; never changes
last_updated: AAAA-MM-DDTHH:MM:SSZ   # set on every edit
generated: { by: <actor>, at: AAAA-MM-DDTHH:MM:SSZ }
sources:
  - id: <stable-key>
    resource: <relative path or URL>
    title: <label>
```

- Every claim from a source carries a footnote labelled with that source's `id` (`[^plano-q2]`), defined at the end of the file.
- `generated.by`: `<tool>/<model>` for an agent (`claude-code/claude-fable-5`), `human:rynalde` for Rynalde.
- Agents write `status: draft`, never add `verified`, never set `stable`. Only Rynalde does (`verified: { by: human:rynalde, at: ... }`).
- An agent that changes a `stable` report sets `status: draft` again and removes nothing from `verified`.

### Dates

- ISO 8601 UTC, from `date -u +%Y-%m-%dT%H:%M:%SZ`; never guessed.
- Concept files: `date` and `last_updated` in frontmatter; every edit sets `last_updated` and `generated.at` to the same instant.
- `index.md` and `log.md` have no frontmatter; last line is `_Created: AAAA-MM-DD · Last updated: AAAA-MM-DDTHH:MM:SSZ_`, refreshed on every edit. Exception: root `knowledge/index.md` keeps `okf_version`, `date`, `last_updated` in frontmatter.

### Indexes

- English, one bullet per file: `* [Title](relative-path) - one-line description`.
- One index per file type. New type: create `knowledge/references/<type>/index.md` and link it from `knowledge/index.md` and `knowledge/references/index.md`.
- A new notebook section also needs its line in `knowledge/notebook/content/cadernos.ts`, with the same title as the section heading.

### Checklist after writing or editing a report

1. Frontmatter complete; `last_updated` and `generated.at` refreshed.
2. Bullet in `knowledge/daily/index.md`; its last-updated line refreshed.
3. Entry at the top of today's heading in `knowledge/log.md` (`* **Creation**: ...` or `* **Update**: ...`); its last-updated line refreshed.
4. Every footnote label matches a `sources[].id`.

## Article (`artigo/`)

- LaTeX, `artigo/main.tex`, `latexmk -pdf`. In Claude Code Desktop, `/latex artigo/main.tex` shows the PDF beside the chat.
- Only content from `stable` reports. If the needed report is `draft`, stop and say so.

## Numbers

- A value enters a report or the article only after code in `flight/sim/` (or a script indexed in `knowledge/references/scripts/`) recomputes it.
- A parameter not measured on the bench is a course example value, never data (`K = 1`, `τ = 1 s`).

## Do not

- Delete or move `knowledge/notebook/`, the plan or the backlog; reports cite them.
- Write LaTeX build files into the project; use `-outdir` outside it.
- Duplicate drone constants or the CrazySim loop: import them from `flight/sim/`.
