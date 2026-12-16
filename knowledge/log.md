# Update log

One entry per day, newest first. The day-by-day detail before 2026-11-23 is in the git history of this file.

## 2026-12-16
* **Creation**: Daily reports [2026-12-15](daily/2026-12-15.md) and [2026-12-16](daily/2026-12-16.md), from the session [handoffs](references/handoffs/index.md) now kept in the bundle; new [flight sessions index](flights/index.md) with concepts for 2026-12-03, 04, 07, 10, 14 and 15 over the raw logs copied from `out/voo_real/`; new [documents index](documents/index.md) with concepts for formation, trajectory and control theory. MEIA was removed from the repository (state before: branch `backup-antes-reestruturacao-2026-12-16`).
* **Update**: bundle moved from `relatorios/` to `knowledge/` in the repository restructuring. `daily/` holds the daily reports, `data/` the CrazySim data, `plans/` the plan and backlog, `levitator/` the bench data, twin, firmware, slides and notebook sections, `notebook/` the formation notebook, `documents/` the LaTeX documents, `flights/raw/` the real flight logs, and `references/` the per-type indexes. Code moved from `estagio/` to `flight/`, `caderno/` to `knowledge/notebook/` and `simulador/` to `flight/sim/` and `knowledge/references/scripts/trajectory/`. All relative links and source resources were updated to the new paths; new indexes: [plans](plans/index.md), [data](data/index.md), [levitator](levitator/index.md).

## 2026-11-30
* **Update**: `relatorios/dados/` now holds data only. The flight and render scripts, shell runners and CrazySim patches stored beside the 2026-11-18 and 2026-11-23 flights were removed (they remain in commit bcf5acb); `simulador/` replaces them. The [bench runs index](references/datasets/index.md) was updated.

## 2026-11-23
* **Creation**: Daily report [2026-11-23](daily/2026-11-23.md). The CrazySim flight results that were outside git (cloud 18/11, lab 23/11, sim_uv and the new simulador) are now kept in `relatorios/dados/crazysim/` and listed in the [bench runs index](references/datasets/index.md); `analisar_voos.py` (commit 1482a06) is indexed in the [scripts index](references/scripts/index.md).
* **Update**: The code of the trajectory document is now the `simulador/` package with a graphical interface (test buttons, live MuJoCo scene, plots). CrazySim is used as a library instead of patched; the loose scripts and `dados/` were removed. The [scripts index](references/scripts/index.md) was updated.
* **Update**: Repository reorganized. The scripts, levitator bench data and CrazySim logs that the reports cite moved to the `backup-antes-da-limpeza-2026-11-23` branch, and every report source that pointed at them now links to that branch on GitHub. The [scripts index](references/scripts/index.md) lists the current scripts and keeps the old ones in a separate section. The [bench runs index](references/datasets/index.md) now links to the backup branch. The [notebooks index](references/notebooks/index.md) gained section 11 (Bode). This log was compacted to one entry per day.
* **Update**: The repository is now governed by documentos/trajetoria. Code that document does not use was removed: the modelling document and `scripts/modelagem_cowling.py` with their outputs, the CrazySim Docker setup, and an unused CrazySim patch. The [scripts index](references/scripts/index.md) was updated.

## 2026-11-12
* **Creation**: Daily report [2026-11-12](daily/2026-11-12.md) and notebook section 03b: 8-state drone model with the firmware velocity command as input, ZOH at 20 Hz, DLQR and DLQT trajectory tracking checked in simulation, with four plots from `scripts/controle_trajetoria_drone.py`.

## 2026-11-11
* **Creation**: Notebook section 02a (drone nonlinear model, step by step) and `scripts/modelo_nao_linear_drone.py`, which derives the model, the hover linearization and the state-space matrices with SymPy.

## 2026-11-10
* **Creation**: Daily report [2026-11-10](daily/2026-11-10.md) (levitator serial telemetry and the PID baseline), the new [bench runs](references/datasets/index.md) file type, and reports [2026-11-03](daily/2026-11-03.md) and [2026-11-04](daily/2026-11-04.md) converted from the CrazySim logs.

## 2026-11-09
* **Initialization**: Bundle created in OKF v0.2, with the first daily report [2026-11-09](daily/2026-11-09.md), notebook section 03a, and one index per file type. The acronyms DLQR, DLQT and PDA were defined, and the scope was trimmed to the supervisor's sheet.

_Created: 2026-11-09 · Last updated: 2026-12-16T18:07:45Z_
