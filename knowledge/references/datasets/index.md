# Bench runs

* [CrazySim, cloud, 2026-11-18](../../data/crazysim/2026-11-18-nuvem/) - five trajectory flights and five perturbation flights of the LQR on the real firmware, run in the cloud: CSV of each flight, videos and the metrics saved at the time (no true-pose files)
* [CrazySim, lab computer, 2026-11-23](../../data/crazysim/2026-11-23-laboratorio/) - the ten flights behind the perturbation table of the trajectory document: per flight the CSV, the true poses at 60 Hz and the logs, plus the metrics and the perturbation figure (the flight tools are in commit bcf5acb)
* [CrazySim, sim_uv.sh, 2026-11-23](../../data/crazysim/2026-11-23-sim_uv/) - ten flights run with the old crazysim/tools/sim_uv.sh; seven were aborted by the flight script
* [CrazySim, simulador package, 2026-11-23](../../data/crazysim/2026-11-23-simulador/) - flights run with the new simulador package (lateral push, circle, figure eight, hover tests); each CSV has the estimated and the true position
* [Levitator, 2026-11-10](../../levitator/data/2026-11-10/) - three step runs (0 to 20 cm) of the current PID firmware; per run a CSV of the serial telemetry, the plot and the error metrics (the same runs were on the backup branch under `dados/levitador/2026-11-10/`)
* [Real flights, raw logs](../../flights/raw/) - flight logs copied from `out/voo_real/` per day (CSV, maps, incidents, map checks)

_Created: 2026-11-10 · Last updated: 2026-12-16T18:04:09Z_
