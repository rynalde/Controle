# Scripts

## Current

All the code of the trajectory document lives in the `simulador/` package, run with `uv run python -m simulador` (GUI) or `uv run python -m simulador figuras` (document figures).

* [Model, LQR and trajectories](../../../simulador/modelo.py) - parameters, nonlinear model, hover matrices, LQR and dlqr, trajectories by differential flatness and the Python simulator
* [Document analyses](../../../simulador/analises.py) - phases 1 to 6 of the document (transfer functions, propulsion, angle limit, linear loop, tracking, robustness, Q/R tuning, discretization), each drawing its document figure
* [MuJoCo tests](../../../simulador/planta_mujoco.py) - open-loop motor steps and closed-loop tests on the Menagerie Crazyflie model
* [Outer loop and emulated firmware](../../../simulador/firmware.py) - LQR split into the cascade, unit conversions, emulated attitude and rate loops, and the model × emulated × CrazySim comparison
* [CrazySim flight](../../../simulador/crazysim.py) - installs and builds CrazySim, runs its physics in our own loop (perturbations and true pose, no patches) and flies through cflib
* [Graphical interface](../../../simulador/app.py) - test buttons, live MuJoCo scene, plots and text output

## Removed

* [CrazySim flight analysis](https://github.com/rynalde/Controle/blob/1482a06/crazysim/tools/analisar_voos.py) - error table against the true simulator pose, aligning the flight and simulator clocks; recomputes the lab metrics of 2026-11-23 cited in the reports
* [Loose scripts before the simulador package](https://github.com/rynalde/Controle/tree/1482a06/scripts) - traj_comum.py, controle_trajetoria_cowling.py, mujoco_crazyflie.py and crazysim/src/lqr_trajetoria.py, merged into simulador/ on 2026-11-23 with identical numerical results
* [Cowling model, modelling document](https://github.com/rynalde/Controle/blob/1482a06/scripts/modelagem_cowling.py) - NED-frame Cowling model and LQR of the former documentos/modelagem; removed on 2026-11-23 because the trajectory document does not use it

## Moved to the backup branch

These scripts are cited by reports up to 2026-11-12 and are kept on the `backup-antes-da-limpeza-2026-11-23` branch.

* [Levitator numerical check](https://github.com/rynalde/Controle/blob/backup-antes-da-limpeza-2026-11-23/verificacao_levitador.py) - recomputes the levitator figures from the Phase 2 and 3 parameters
* [Drone state-space control, sheet item 1](https://github.com/rynalde/Controle/blob/backup-antes-da-limpeza-2026-11-23/scripts/controle_drone_item1.py) - per-axis model of the firmware-stabilised drone with velocity input
* [Levitator serial telemetry and error metrics](https://github.com/rynalde/Controle/blob/backup-antes-da-limpeza-2026-11-23/scripts/plot_levitador_serial.py) - PID firmware telemetry, plots and error metrics per reference step
* [Crazyflie firmware figures, sheet item 2](https://github.com/rynalde/Controle/blob/backup-antes-da-limpeza-2026-11-23/scripts/firmware_crazyflie.py) - PWM-to-thrust map, hover PWM and velocity-loop time constants of firmware 2026.08
* [Crazyflie nonlinear model, sheet item 2](https://github.com/rynalde/Controle/blob/backup-antes-da-limpeza-2026-11-23/scripts/modelo_nao_linear_drone.py) - nonlinear model with the firmware PID cascade, the reduced model, and the SymPy derivation behind notebook section 02a
* [Drone velocity-input model and trajectory tracker, sheet items 1 to 3](https://github.com/rynalde/Controle/blob/backup-antes-da-limpeza-2026-11-23/scripts/controle_trajetoria_drone.py) - 8-state model, ZOH at 20 Hz, DLQR and finite-horizon DLQT behind notebook section 03b

_Created: 2026-11-09 · Last updated: 2026-11-23T15:55:39Z_
