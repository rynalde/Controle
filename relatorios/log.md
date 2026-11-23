# Update log

## 2026-11-12
* **Update**: Notebook section 03b now gathers the whole nonlinear modelling in part 2 (hypotheses, variables, translation, firmware attitude and thrust loops, full model, list of nonlinearities, validation and validity range); [2026-11-12](/diario/2026-11-12.md) and the [notebooks index](/references/notebooks/index.md) were updated.
* **Update**: [2026-11-12](/diario/2026-11-12.md) now lists the four plots of section 03b and the velocity-step comparison between the 8-state and the full model.
* **Update**: Notebook section 03b gained four plots (velocity step, z-plane poles, tracking and control effort), written by the new `graficos` part of `scripts/controle_trajetoria_drone.py`; the [scripts index](/references/scripts/index.md) entry was updated.
* **Creation**: Daily report [2026-11-12](/diario/2026-11-12.md): drone state-space model with velocity input and the DLQR/DLQT trajectory tracker, checked in simulation.
* **Creation**: Notebook section [03b Modelo em espaço de estados e controlador de trajetória do quadricóptero](/references/notebooks/index.md), written in article form: 8-state model with the firmware velocity command as input, hover linearization, ZOH, flatness-based trajectory, DLQR and DLQT; the [scripts index](/references/scripts/index.md) now lists `scripts/controle_trajetoria_drone.py`, which recomputes its figures.

## 2026-11-11
* **Update**: `scripts/modelo_nao_linear_drone.py` now derives the equations, the hover linearization and the state-space matrices with SymPy (parts `deducao`, `linearizacao`, `espaco_estados`); the [scripts index](/references/scripts/index.md) entry was updated.
* **Creation**: Notebook section [02a O modelo não linear do drone, passo a passo](/references/notebooks/index.md), a didactic version of sheet item 2 with figures; the nonlinear model script gained the reduced model (`reduzido`).
* **Update**: The [scripts index](/references/scripts/index.md) now lists `scripts/modelo_nao_linear_drone.py`, the nonlinear Crazyflie model for sheet item 2.

## 2026-11-10
* **Creation**: Daily reports [2026-11-03](/diario/2026-11-03.md) and [2026-11-04](/diario/2026-11-04.md), converted to Portuguese from the CrazySim logs (`crazysim/relatory/`), which were copied into this repository with the rest of CrazySim.
* **Update**: The [scripts index](/references/scripts/index.md) now lists `scripts/firmware_crazyflie.py` (firmware 2026.08 figures and the battery charge table used in the 2026-11-04 report).
* **Creation**: Daily report [2026-11-10](/diario/2026-11-10.md): serial telemetry with error metrics for the levitator bench and three runs of the current PID as the baseline for sheet item 1.
* **Creation**: New file type [Bench runs](/references/datasets/index.md), linked from the root and references indexes; first entry is the 2026-11-10 levitator runs.
* **Update**: The [scripts index](/references/scripts/index.md) now lists `scripts/plot_levitador_serial.py`.

## 2026-11-09
* **Creation**: Notebook section [03a Do modelo ao computador](/references/notebooks/index.md) (controllability, ZOH and T_s for the drone outer loop), added to the notebooks index; the scripts index now lists the item 1 drone script.
* **Update**: Trimmed [2026-11-09](/diario/2026-11-09.md) and the notebook backlog to the internship scope (the supervisor's sheet); the next day now points to the drone nonlinear model.
* **Update**: [2026-11-09](/diario/2026-11-09.md) now defines PDA as Programação Dinâmica Aproximada; only the "CM" in PDA-CM stays open.
* **Update**: [2026-11-09](/diario/2026-11-09.md) now defines DLQR, DLQT and the meaning of "on-line"; the DLQT acronym left the open questions.
* **Update**: Added `date` and `last_updated` to every file in the bundle.
* **Creation**: Added one index per file type under [references](/references/): notebook sections, plans and scripts. Indexes are now in English.
* **Creation**: First daily report, [2026-11-09](/diario/2026-11-09.md).
* **Initialization**: Bundle created in Open Knowledge Format (OKF) v0.2.

_Created: 2026-11-09 · Last updated: 2026-11-12T14:38:44Z_
