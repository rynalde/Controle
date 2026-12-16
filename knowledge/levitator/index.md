# Levitator

Study material of the pneumatic levitator bench.

* [Digital twin](twin/) - Rust GPUI application with a MuJoCo simulation of the levitator, the Arduino view and the log file view
* [PID firmware](firmware/levitator_pid/) - discrete PID firmware (Tustin integral, anti-windup, filtered derivative) for the bench
* [Bench data, 2026-11-10](data/2026-11-10/) - three step runs of the PID firmware with CSV telemetry, plots and error metrics
* [Slides](slides/) - HTML presentation of the levitator
* [Notebook sections](notebook/sections/) - levitator notebook sections 00 to 11, from roadmap to Bode and margins
* [Notebook widget](notebook/widgets.js) - interactive widget used by the levitator notebook sections
* [Serial telemetry script](plot_levitador_serial.py) - reads the serial output, plots height, error and PWM and saves CSV, plot and metrics per run
* [Numerical check](verificacao_levitador.py) - recomputes the levitator figures from the Phase 2 and 3 parameters

_Created: 2026-11-10 · Last updated: 2026-12-16T18:04:09Z_
