# LCP/UFMA Crazyflie formation control

Development environment, Docker image and test simulation for formation control with N Crazyflie 2.1
(Lighthouse deck, Lighthouse V2 with 2 base stations), Crazyswarm2 and CrazySim. Period: 2026-10-22 to 2026-12-18.

```
lcp_formation_core/          formation logic (pure Python, no ROS): control laws + metrics
ros2_ws/src/lcp_formation/   ROS 2 nodes that connect the core to Crazyswarm2 (mission, smoke, launch)
config/                      Crazyswarm2 YAMLs (hw, sim), Lighthouse config, error model, cfcli swarm
sim/patches/ sim/spawn/      CrazySim patch (Lighthouse error model + ground truth log), spawn files
scripts/                     Lighthouse tools (cflib), run analysis, versions
tests/unit|bindings|sitl     3 test levels
docker/ compose.yaml .devcontainer/ host/   environment
```
Versions and commit SHAs: [VERSIONS.md](VERSIONS.md).

## Safety rules

- Nothing in `make test*` talks to real hardware. Only `radio-scan`, `lh-check`, `lh-write` and the scripts in
  `scripts/lh_*.py` use the Crazyradio, and none of them starts the motors.
- `ros2 run lcp_formation mission` **flies**. On hardware, use it only with the pre-flight checklist below.
- **Never flash the CrazySim firmware (`/opt/CrazySim/crazyflie-firmware`) on a real Crazyflie.** It is a modified
  firmware for software-in-the-loop only. Real Crazyflies get the official release (2026.08 or newer) via cfclient.

## 1. Host setup (once)

Use a native Linux host (Ubuntu 22.04/24.04 recommended). Docker Desktop on macOS/Windows runs a VM: more latency and
difficult USB access.

```bash
bash host/setup_host.sh      # needs sudo; then log out and in again
```
The script:
1. installs Docker Engine + Compose plugin from Docker's apt repository (Ubuntu only; on other distros it checks that
   Docker exists), enables the daemon and adds you to the `docker` group;
2. installs `host/99-bitcraze.rules` (Bitcraze "USB permissions" page: 1915:7777 Crazyradio, 1915:0101 bootloader,
   0483:5740 Crazyflie USB; `MODE="0664"`, `GROUP="plugdev"`) in `/etc/udev/rules.d/`. The container has no udev, so
   the rules must be on the host;
3. adds you to `plugdev` and to the serial group (`dialout` on Ubuntu, `uucp` on Arch) for the base station USB port;
4. reloads udev;
5. writes `USER_UID`, `USER_GID`, `PLUGDEV_GID`, `DIALOUT_GID` into `.env`.

Check: `ls -l /etc/udev/rules.d/99-bitcraze.rules; grep GID .env; docker run --rm hello-world`.

## 2. Build and use the containers

```bash
make build        # docker compose build dev ci   (first build ~15-25 min; BuildKit caches apt/pip)
make dev          # start the dev container (X11, GPU) in the background
make shell        # bash in the dev container (ROS sourced)
make hw-shell     # container with USB + serial access (profile "hardware")
make ci           # run all tests in the ci container
```
For X11 apps (rviz2, cfclient, MuJoCo viewer) allow local containers once per login if your X server asks for it:
`xhost +si:localuser:$USER` (Omarchy/Hyprland XWayland works without it). Check: `glxinfo -B` in the dev container.

**NVIDIA GPU** (OpenGL on the NVIDIA card + CUDA in the dev/hw containers): `host/setup_host.sh` installs the NVIDIA
Container Toolkit when `nvidia-smi` exists, configures Docker, and sets `COMPOSE_FILE=compose.yaml:compose.nvidia.yaml`
in `.env`. Check: `nvidia-smi` and `glxinfo -B | grep renderer` (NVIDIA) in the dev container. MuJoCo physics runs on
the CPU; the GPU only renders the viewer. Without the override the viewer uses the Intel/AMD GPU through `/dev/dri`.
The VS Code dev container uses only `compose.yaml`.
VS Code: "Reopen in Container" uses `.devcontainer/devcontainer.json` (service `dev`).

Image stages (`docker/Dockerfile`): `base` (ROS 2 + Crazyswarm2 apt, cflib, firmware bindings, CrazySim, cfcli),
`ci` (no GUI; CrazySim runs without its viewer), `dev` (+rviz2, cfclient in `/opt/cfclient`, Qt/X11 libs), `firmware` (optional, `make build-firmware`:
builds the 2026.08 `app_peer_to_peer` example as a toolchain check). Jazzy: set `ROS_DISTRO=jazzy` and the Jazzy
digest/snapshot from `.env.example`.

Checks in the container:
```bash
ros2 pkg list | grep crazyflie
python3 -c 'import cflib, cffirmware; import cflib.crtp.udpdriver'
cfcli --version
```

## 3. Crazyswarm2 configuration

- `config/crazyflies_hw.yaml`: cf1..cf3 on `radio://0/80/2M/E7E7E7E701..03` (one channel, different addresses).
  **Set the channel/addresses of your Crazyflies** here and in `config/swarm/lcp.yaml`. Motion capture is off
  (`tracking: "vendor"`); firmware params: `commander.enHighLevel=1`, `stabilizer.estimator=2` (Kalman),
  `stabilizer.controller=1` (PID), `lighthouse.systemType=2` (V2); pose logged at 20 Hz.
- `config/crazyflies_sim.yaml`: the same robots on `udp://127.0.0.1:19850+N`, type `cf_sim`, no `lighthouse.*`
  params (no deck in SITL). Initial positions = `sim/spawn/triangle.txt`.
- Launch (always `mocap:=False`, no joystick):
  ```bash
  ros2 launch lcp_formation crazyswarm.launch.py config:=hw backend:=cflib
  ```

## 4. Lighthouse V2 procedure (hardware steps are done by the operator)

1. **Firmware**: with cfclient 2026.8 (`cfclient` in the dev/hw container), Connect → Bootloader, flash release
   **2026.08 or newer** on every Crazyflie; the release also updates the Lighthouse deck. Give each Crazyflie its
   address/channel (Connect → Configure 2.x) to match `config/crazyflies_hw.yaml`.
2. **Base station channels**: Lighthouse tab → *Set BS channel*. Connect **one** base station at a time by USB,
   *Scan base station*, choose a different channel for each (e.g. 1 and 2), *Set channel*. (USB serial: use the hw
   container.)
3. **Geometry**: one Crazyflie, Lighthouse tab → *Start set up*: origin sample, X-axis sample (1 m on +X),
   XY-plane samples, XYZ-space samples across the flight volume, then **verification samples** at other points.
   Check *Max Verification Sample Error*; redo samples with large errors.
4. **Export**: *Export configuration* → save as `config/lighthouse/lh_system.yaml` (replaces the placeholder).
5. **Swarm** (cfcli, `docs/swarm.md`): `config/swarm/lcp.yaml` lists the Crazyflies; the Makefile imports it as
   swarm `lcp` before each command.
6. **Write to all Crazyflies** (hw container, radio only):
   ```bash
   make lh-write     # cfcli swarm lh write --swarm lcp -i config/lighthouse/lh_system.yaml
   make lh-check     # cfcli swarm lh check ... ; exit code 60 = a Crazyflie differs
   ```
   Fallback with cflib: `python3 scripts/lh_upload.py config/lighthouse/lh_system.yaml` (URIs from the hw YAML).
7. **Measure** (Crazyflie on the floor, motors off):
   ```bash
   python3 scripts/lh_precision.py radio://0/80/2M/E7E7E7E701 --seconds 30     # mean and std of x/y/z
   python3 scripts/lh_static_accuracy.py radio://0/80/2M/E7E7E7E701 points.csv # error at measured points
   ```
   `points.csv`: `name,x,y,z` per line, metres in the Lighthouse frame (tape-measured).

## 5. Tests and simulation

All formation logic is in `lcp_formation_core` (`vs` virtual structure, `lf` leader-follower, `consensus`; metrics:
formation error = mean distance to target point, convergence time = time until the error stays below 5 cm,
minimum distance between Crazyflies). The ROS node `mission` only streams the core's output as `cmd_position`
(setpoint = position + 0.5 s × velocity command, |v| ≤ 0.3 m/s).

| Target | What | Runtime |
|---|---|---|
| `make test-unit` | `tests/unit`: control laws on single integrators, metrics, error model. No ROS. | < 5 s |
| `make test-bindings` | `test_python/` of firmware 2025.02 bindings; Crazyswarm2 `backend:=sim` takeoff/go_to/land (`smoke`) | ~1 min |
| `make test-sitl` | CrazySim MuJoCo `cf2x_L250`, 3 Crazyflies, `--sensor-noise --ground-effect --downwash`, Crazyswarm2 `backend:=cflib`, mission: takeoff 0.5 m → 0.6 m triangle → turn 90° → land; ideal and with the Lighthouse error model | ~3 min |
| `make test` | all three | |

Each SITL test starts a new simulator (copies `sim/spawn/triangle.txt` into CrazySim's `drone_spawn_list/`), records
`/cfN/pose` (20 Hz) and `/formation/targets` with `ros2 bag`, stops everything, then `scripts/analyze_run.py` writes
into `out/sitl/<case>/`: `pose_cfN.csv`, `targets.csv`, `gt/gt_cfN.csv` (simulator ground truth), `metrics.json`,
`trajectories.png`, `error.png`. Pass criteria (first pass): formation error (mean over the last 3 s of the
form and hold phases, ground truth) < 5 cm ideal / < 8 cm with the error model; convergence < 10 s; minimum
distance > 0.3 m during the whole flight. Crazyflie 2.1 Brushless: `SITL_MODEL=cf21B_500 make test-sitl`.

**Watch the 3D simulator and try the algorithms** (MuJoCo viewer opens on your display; X11 or XWayland):
```bash
make sim                       # virtual structure, ideal Lighthouse
make sim LAW=consensus LH=1    # consensus, with the Lighthouse error model
make sim LAW=lf                # leader-follower
```
Each run writes `out/sitl/<law>[_lh]/` (metrics.json, error.png, trajectories.png, CSV). Extra mission options
pass through in the dev container: `python3 scripts/sitl_run.py --law vs --side 0.8 --rotate-deg 180`.
New control laws: add a function to `lcp_formation_core/formation.py`, register it in `LAWS`, add a unit test.

Manual SITL session, step by step (dev container, viewer on your display):
```bash
cp sim/spawn/triangle.txt $CRAZYSIM_DIR/tools/crazyflie-simulation/drone_spawn_list/
bash $CRAZYSIM_DIR/tools/crazyflie-simulation/simulator_files/mujoco/launch/sitl_multiagent_text.sh \
     -m cf2x_L250 -f triangle.txt --sensor-noise --ground-effect --downwash      # terminal 1
make ws && source ros2_ws/install/setup.bash
ros2 launch lcp_formation crazyswarm.launch.py config:=sim backend:=cflib       # terminal 2
ros2 run lcp_formation mission --law consensus                                  # terminal 3
```

**Backend fallback**: the SITL test uses `backend:=cflib` (apt Crazyswarm2 1.0.7). If a feature is missing there,
try `backend:=cpp` with the Crazyswarm2 submodule of CrazySim (`/opt/CrazySim/crazyswarm2_ws`, which adds UDP to the
C++ backend). Build it in a separate workspace and do not source it together with the apt Crazyswarm2: only one
Crazyswarm2 installation may be active.

### Lighthouse V2 error model

CrazySim sends a perfect pose to the firmware at every physics step (1 kHz). `sim/patches/` changes the MuJoCo
pose sender: with `LH_ERROR_MODEL=config/lh_error_model.yaml` and `enabled: true` it sends the pose at 50 Hz with
Gaussian jitter (σ 0.5 mm), a constant bias per Crazyflie (random direction, 0–3 cm) and optional dropouts
(line-of-sight loss), all from a fixed seed. Off by default. The orientation stays perfect.
**This model is an approximation of Bitcraze's published figures. It does not replace the hardware tests.**

## 6. Hardware session

1. `make hw-shell`; plug in the Crazyradio (PA or 2.0) — no restart needed.
2. `make radio-scan` (cfcli swarm scan): each Crazyflie answers. No motors.
3. `make lh-check`: all Crazyflies have the same Lighthouse config.
4. Pre-flight checklist before `mission` on hardware: batteries charged; Lighthouse tab shows *LH ready* and the
   positions are right; `lh_precision.py` std < 1 mm; flight area clear; someone ready with the emergency stop
   (`ros2 service call /all/emergency std_srvs/srv/Empty`). Then:
   ```bash
   ros2 launch lcp_formation crazyswarm.launch.py config:=hw backend:=cflib
   ros2 run lcp_formation mission --law vs
   ```

## Deviations from the original plan (and why)

| Plan | Done | Why |
|---|---|---|
| cflib from source at 99ad0e3 if pip lacks it | pip `cflib==0.1.34 --no-deps` | 0.1.34 already contains 99ad0e3. `--no-deps` because cflib pins numpy 2 |
| numpy latest | numpy 1.26.4 | ROS 2 Humble/Jazzy message extensions are built against numpy 1.x |
| cfclient in the ROS python | cfclient in venv `/opt/cfclient` | cfclient needs numpy ≥ 2.2 and PyQt6 |
| cfcli from release assets | release tarball (sha256 checked) on Jazzy; **built from tag 0.18.0 on Humble** | the release binary needs glibc 2.39; Ubuntu 22.04 has 2.35 |
| `apt install ros-<distro>-crazyflie*` | packages listed one by one | the glob also installs the `-dbgsym` packages |
| ci: Xvfb for the MuJoCo viewer | ci runs CrazySim without the viewer (`CRAZYSIM_VIS=`, `sim/patches/0002`) | under Xvfb (software OpenGL) the viewer renders inside the physics loop: real-time factor 0.024, the Crazyflies cannot fly. Headless: 0.94 |
| — | `sim/patches/0001` also calls `mj_forward()` before the first step | upstream bug: with `--ground-effect` and no viewer, CrazySim crashes (`mj_ray: vector length is too small`) |
| README `git submodule update --init tools/.../drone-models` | same command run inside `tools/crazyflie-simulation` | `drone-models` is a nested submodule; the README path fails from `crazyflie-firmware` |
| CrazySim `make all` | `make cf2` unless `WITH_GAZEBO=true` | `make all` also builds the Gazebo plugin, which needs gz-sim |
| Gazebo per CrazySim README (Garden) | Gazebo Harmonic (`gz-harmonic`), untested | Garden is end-of-life; the plugin accepts gz-sim 7 or 8 |
| `/dev/bus/usb` + base station serial port | `/dev:/dev` + cgroup rules 189/166 | a single serial node must exist at container start; binding `/dev` gives hotplug for both |
| CrazySim `git clone --recursive` | shallow fetch of the same pinned commit + `submodule update --init --recursive --depth 1` | the full CMSIS_5 history is several GB (hours at lab bandwidth); same files |
| — | pytest 7.4.4 | pytest 8 removed an argument that Humble's launch_testing plugin uses |
| apt versions pinned | ROS packages from snapshots.ros.org (dated) | packages.ros.org keeps only the latest version |
