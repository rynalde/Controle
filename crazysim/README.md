<div align="center">

# 🚁 LCP Crazyflie: basic flight with one drone

**Take off, fly a square, land: the same script in a 3D simulator and on the real drone.**

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)
![Crazyswarm2](https://img.shields.io/badge/Crazyswarm2-1.0.7-0B7285)
![cflib](https://img.shields.io/badge/cflib-0.1.34-3776AB?logo=python&logoColor=white)
![MuJoCo](https://img.shields.io/badge/CrazySim-MuJoCo_3.17-5C3EE8)
![Docker](https://img.shields.io/badge/runs_in-Docker-2496ED?logo=docker&logoColor=white)
![Linux](https://img.shields.io/badge/host-Linux-FCC624?logo=linux&logoColor=black)

</div>

Fly **one Crazyflie 2.1** in a **3D simulator** on your computer and on the **real drone** (Crazyradio +
Lighthouse V2 positioning). Everything runs in one Docker container, so the only thing you install on your
computer is Docker.

> [!NOTE]
> The earlier formation-control work (3 drones, control laws, Lighthouse error model) is in the git
> branch `formacao-v0`: `git switch formacao-v0`.

## 🧭 1. How it works

```mermaid
flowchart TD
    code["🐍 src/basic_flight.py<br/>(cflib, talks to the drone directly)"]
    ros["⌨️ ros2 service call ...<br/>via the Crazyswarm2 server (optional)"]
    sim["🖥️ CrazySim<br/>real Crazyflie firmware compiled for the PC<br/>+ MuJoCo physics + 3D viewer"]
    hw["📡 Crazyradio (USB) → 🚁 Crazyflie 2.1<br/>Lighthouse deck: position from the<br/>2 base stations, computed on board"]
    code -- "--sim: udp://127.0.0.1:19850" --> sim
    code -- "radio://0/80/2M/E7E7E7E702" --> hw
    ros -. "make sim / make hw" .-> sim
    ros -.-> hw
```

- **Crazyflie firmware** runs the controllers and estimates the drone's position. Your code only sends
  high-level commands: "take off to 0.5 m", "go to (x, y, z) in 3 s", "land".
- **cflib** is Bitcraze's Python library. `src/basic_flight.py` uses it to talk to the drone directly, over the
  radio or, in the simulator, over UDP. No server is needed.
- **Crazyswarm2** is the ROS 2 interface (section 5.2). Its server turns ROS 2 service calls into radio packets.
  Use it *or* `basic_flight.py`, not both at the same time: only one program can talk to a drone.
- **CrazySim** runs the *real* firmware on your PC (software-in-the-loop) and simulates the physics with
  MuJoCo. For your code the only difference is the address: `udp://...` instead of `radio://...`.
- **Lighthouse V2**: two SteamVR base stations sweep the room with infrared light; the Lighthouse deck on the
  Crazyflie measures the sweeps and the firmware computes its position (a few mm at rest). For that, the
  drone must know **where the base stations are** (the *geometry*, section 6.1). In the simulator, CrazySim
  gives the firmware its exact position instead.

## 🗂️ 2. Repository layout

Each top-level folder has one concern:

```
src/                  APPLICATION: code that flies the drone
  basic_flight.py       the example: checks, takeoff, hover, (square), land. Put your flight scripts here.
  drone.py              connect, config (DRONE), live state stream; reuse it in new scripts
  room_map.py           the room's base station map: read, compare, write
  preflight.py          checks on the ground (battery, motors, Kalman, Lighthouse)
  flight.py             flight plan, in-flight safety, fly()
config/               CONFIGURATION read at run time
  crazyflie_sim.yaml    simulated Crazyflie (udp://127.0.0.1:19850)
  crazyflie_hw.yaml     real Crazyflies: cf1 E7E7E7E702 (flown), cf2 E7E7E7E703 (enabled: false, not flown)
  lighthouse.yaml       the room's base station map; basic_flight.py copies it to every drone
tools/                TOOLS for the operator/developer (they do not fly)
  sim.sh                starts the simulator (+ Crazyswarm2 server unless --no-server)
  battery.py            battery % of every drone in crazyflie_hw.yaml (make battery)
  lh_geometry.py        makes the room map (--solve: Bitcraze's multi-sample estimation, or --save from a proven drone)
  multi_bs_geometry_estimation.py  Bitcraze's example (cflib 0.1.34), unchanged; used by lh_geometry --solve
  lh_position.py        step-by-step Lighthouse status/geometry and position (read-only)
  lh_precision.py       Lighthouse check: noise of the position at rest
  versions.sh           writes the installed versions into VERSIONS.md (make versions)
docs/references/      REFERENCE CODE: read it, do not run it from the project
  gawane.py             the lab's earlier PyQt5 GUI (geometry, Kalman log, setpoints); its write button stores fake calibration
relatory/             DAILY LOGS (Google's Open Knowledge Format, OKF v0.2)
  index.md              list of days; add one line per new day
  YYYY-MM-DD.md         one day: copy the last one, keep the frontmatter, `type: Daily Log`
plano-de-trabalho/    SIGNED INTERNSHIP PLAN (OKF v0.2, Portuguese): one file per section, etapas/ per phase
tests/                AUTOMATIC CHECKS
  test_sim_flight.py    basic_flight in the simulator must pass (make test)
infra/                ENVIRONMENT (you rarely touch it)
  docker/               the image: Dockerfile, pinned package lists, ROS snapshot key
    crazysim-patches/   small changes applied to CrazySim when the image is built
  host/                 one-time host setup: setup.sh, USB rules (99-bitcraze.rules)

Makefile              all commands (make help)
compose.yaml          the container (GUI, USB radio, serial port); compose.nvidia.yaml adds the NVIDIA GPU
README.md, VERSIONS.md
```

## 🛠️ 3. One-time setup

You need a **native Linux** PC (Ubuntu 22.04/24.04, or Arch-based like Omarchy). Docker Desktop on
macOS/Windows runs Linux in a virtual machine; USB radio access and the 3D viewer are difficult there.

```bash
git clone <this repository> && cd CrazySim
bash infra/host/setup.sh     # asks for your sudo password
```
`infra/host/setup.sh` does, once:
1. installs Docker Engine + Compose (Ubuntu) and adds you to the `docker` group;
2. installs `infra/host/99-bitcraze.rules` in `/etc/udev/rules.d/`, so the Crazyradio and the Crazyflie USB port can
   be used without root (the container has no udev, so the rules must be on the host);
3. adds you to `plugdev` (USB) and `dialout`/`uucp` (serial port of the base stations);
4. if an NVIDIA GPU is present: installs the NVIDIA Container Toolkit and enables `compose.nvidia.yaml`;
5. writes your user/group IDs into `.env` (the container user gets the same IDs as you, so files in the
   repository stay yours).

**Log out and log in again** so the new groups apply (do not use `sudo make ...`). Then build the image
(~15 min the first time):

```bash
make build
```

## 🖥️ 4. First flight in the simulator

Terminal 1, start the simulator:
```bash
make sim-only
```
A MuJoCo window opens with one Crazyflie on the ground. Wait ~5 s for the firmware to boot.

Terminal 2, fly:
```bash
make flight-sim
```
The drone takes off to 0.5 m, hovers, flies a 0.5 m square, and lands. The terminal prints each target, the
measured position and the error, then `PASS`. Stop the simulator with **Ctrl-C** in terminal 1.

> [!WARNING]
> `make flight` (without `-sim`) flies the **real** drone over the radio, not the simulator.

**3D viewer controls:** left-drag rotates, right-drag moves, scroll zooms, double-click selects a body.

## 🎮 5. The basic commands

### 5.1 How `basic_flight.py` works, step by step

[`src/basic_flight.py`](src/basic_flight.py) is a short script whose `run()` reads top to bottom like a
pilot's routine: **connect → check → fly → land**. Each step lives in its own module: `drone.py` (connect,
state), `room_map.py`, `preflight.py` (checks) and `flight.py` (fly, safety limits).

**1. Connect.** It reads the drone's address from `config/crazyflie_hw.yaml` (or `crazyflie_sim.yaml` with
`--sim`) and connects with cflib. It switches on the firmware's *high-level commander*, the part of the firmware
that understands "take off", "go to" and "land" and does all the motor control itself.

**2. Start a live data feed.** Every 20 ms the drone sends its position (x, y, z), battery voltage, power
state and which base stations it uses. The script keeps the latest values in a dictionary called `state`.

**3. Pre-flight checks.** The drone only takes off if all of these pass:

| Check | Passes when | Why |
|---|---|---|
| Battery (`check_battery`) | ≥ `voltage_critical` at rest (warning below `voltage_warning`), from the robot type in `config/crazyflie_hw.yaml`: 3.7 / 3.8 V, Crazyswarm2's values (`chooser.py`, docs2/usage.rst); and USB unplugged | Low battery = weak motors and drift. On USB the voltage reads too high. |
| Motors (`check_motors`) | Bitcraze's propeller test (each motor spins alone for 50 ms) and battery test (all four, voltage drop ≤ 0.7 V) pass. The firmware only judges the propellers if `health.propTestThreshold` > 0 (default 0); otherwise the script says "not judged" and only the battery test counts | A cracked propeller or worn battery means a drone that cannot lift or shakes (2026-11-03, E701). Not run by `make flight-test`: it spins the motors. |
| Room map (`use_room_map`) | the drone has `config/lighthouse.yaml` (geometry, and calibration by base station uid); if not, both are copied as Bitcraze's `examples/lighthouse/upload_geos.py` does, read back and checked, and the drone must confirm it was saved in its flash | A stale or guessed map flies the drone the wrong way. |
| Kalman reset (`reset_estimator`) | the position estimate becomes stable | Starts the position estimate fresh, as Bitcraze's examples do. |
| Lighthouse (`check_lighthouse`) | both base stations in use (short dropouts ≤ 0.5 s are normal). Convergence of the estimate is Bitcraze's `reset_estimator` check, just before | One base station alone is not enough to fly safely. |
| Start height | the drone on the floor reads \|z\| ≤ 0.1 m | Anything else means the map does not fit the room. |

The simulator skips the motor, map and Lighthouse checks (it has none of them).

**4. Remember the start.** The position on the ground becomes `start`. Every target is measured **from
there**, so the drone flies the same pattern wherever you put it.

**5. Fly** (`fly`):
1. take off to `HEIGHT` (0.5 m) in `TAKEOFF_TIME` (5 s);
2. hover for `HOVER_TIME` (3 s);
3. with `--full-trajectory` (`make flight-full`): visit the 4 corners of a `SIDE` (0.5 m) square, `MOVE_TIME`
   (3 s) per corner: (+0.5, 0) → (+0.5, +0.5) → (0, +0.5) → back to start;
4. land in `LAND_TIME` (2.5 s) and stop the motors.

After each step it prints the target, where the drone really is, and the error. An error above `TOLERANCE`
(15 cm) counts as a failure. At the end it prints `PASS` or `FAIL: [...]` (exit code 0 or 1):

```
takeoff     goal [0.   0.   0.52]  at [-0.001 -0.001  0.517]  error 0.003 m  battery 4.06 V
square 1    goal [0.5  0.   0.52]  at [ 0.496  0.     0.543]  error 0.023 m  battery 4.02 V
...
PASS
```

**6. Safety while flying.** While the drone flies, the script does not just sleep: `wait_safely` looks at the
live data every 50 ms and **lands at once** if the battery runs low or a base station is lost for more than
0.5 s. The landing is in a `finally:` block, so the drone also lands after any error or **Ctrl-C**.
It **cuts the motors** instead (landing would make it worse) if the position leaves the planned flight by more
than `FENCE` (0.5 m: wrong map, drone pushed or tipped) or the motors run near full power for 0.5 s without
the drone leaving the floor.

**Change it:** edit the numbers at the top of the file (`HEIGHT`, `SIDE`, `MOVE_TIME`, `TOLERANCE`, ...) and
run it again. No build step. To write your own flight, copy the file and change `fly()`; the commands are
`commander.takeoff(height, seconds)`, `commander.go_to(x, y, z, yaw, seconds)` and
`commander.land(height, seconds)`. They **return at once**; the drone runs them in the background, so wait
at least the duration before the next command (`wait_safely(state, seconds)` does that safely).

### 5.2 The same commands from the terminal (ROS 2)

Start the Crazyswarm2 server first: `make sim` (simulator) or `make hw` (real drone). Then in `make shell`:

```bash
# take off to 0.5 m in 2 s
ros2 service call /cf1/takeoff crazyflie_interfaces/srv/Takeoff "{height: 0.5, duration: {sec: 2}}"

# go to x=0.5, y=0, z=0.5 in 2 s (yaw in degrees)
ros2 service call /cf1/go_to crazyflie_interfaces/srv/GoTo \
  "{goal: {x: 0.5, y: 0.0, z: 0.5}, yaw: 0.0, duration: {sec: 2}}"

# move 0.2 m in +y from where it is now
ros2 service call /cf1/go_to crazyflie_interfaces/srv/GoTo \
  "{relative: true, goal: {x: 0.0, y: 0.2, z: 0.0}, yaw: 0.0, duration: {sec: 2}}"

# land
ros2 service call /cf1/land crazyflie_interfaces/srv/Land "{height: 0.03, duration: {sec: 2}}"

# watch the position (20 Hz)
ros2 topic echo /cf1/pose --field pose.position

# EMERGENCY: stop the motors immediately (the drone falls)
ros2 service call /cf1/emergency std_srvs/srv/Empty
```

Other useful commands: `ros2 service list | grep cf1`, `ros2 topic list`,
`ros2 interface show crazyflie_interfaces/srv/GoTo`. Stop the server before running `basic_flight.py`.

### 5.3 Simulator options

`tools/sim.sh` starts CrazySim with the standard Crazyflie 2.x model (`cf2x_L250`), IMU sensor noise and
ground effect. For the Crazyflie 2.1 Brushless: `SITL_MODEL=cf21B_500 make sim-only` (in `make shell`).
Other CrazySim options (wind, turbulence, ...) are listed by
`bash $CRAZYSIM_DIR/tools/crazyflie-simulation/simulator_files/mujoco/launch/sitl_singleagent.sh -h`
in `make shell`.

## 🚁 6. Flying the real Crazyflie

> [!WARNING]
> **Safety first.** Fly in a clear area, ideally with a net, at least 0.5 m away from people. Be ready to
> catch the drone or press **Ctrl-C** (it lands). Start with `make flight` (hover only) before the square.

### 6.1 One-time hardware preparation

Plug the Crazyradio (PA or 2.0) into the PC, run `make shell`, then `cfclient`:

1. **Update the firmware** (Crazyflie and Lighthouse deck): *Connect → Bootloader*, choose the latest release
   (2026.08 or newer) and flash. It updates the Lighthouse deck too.
2. **Radio address**: our Crazyflie answers on `radio://0/80/2M/E7E7E7E702`, the URI in
   `config/crazyflie_hw.yaml` (a new one answers on the factory default `E7E7E7E7E7`). If you change it
   (*Connect → Configure 2.x*), change the YAML too.
3. **Base station channels**: the two base stations must use different channels. Lighthouse tab →
   *Set BS channel*: connect **one** base station at a time over USB, *Scan base station*, choose channel 1 for
   the first and 2 for the second, *Set channel*.
4. **Close cfclient** (only one program can use the Crazyradio).
5. **Geometry** (tell the drone where the base stations are). The base stations are fixed, so the room has
   **one** map, `config/lighthouse.yaml`. **Nothing to run before a flight:** `basic_flight.py` (also
   `make flight-test`) compares the drone's map with the room map and copies the room map onto the drone
   (saved in its flash) only if they differ. Every drone gets the same map, so all share the same axes.

   **Making the room map** (once, and again only if a base station moves), in `make shell`:
   - From a drone whose square flight (`make flight-full`) went right:
     `python3 tools/lh_geometry.py radio://0/80/2M/E7E7E7E702 --save`
   - Or a new one, after moving a base station: `python3 tools/lh_geometry.py --solve`. It runs Bitcraze's
     multi-sample estimation (`examples/lighthouse/multi_bs_geometry_estimation.py`) step by step: the
     origin, exactly 1 m along +x, one or more points on the floor (not on the x axis), then points in the
     flight space (rotate the drone quickly around z at each one), then press return. Switch the drone on
     about 20 s before, so it has the base station calibration. One spot alone has two mirror-image answers
     per base station; the extra points resolve that. The map is written only if cflib says the solution is
     OK, and becomes the room map at once: still prove it with `make flight` then `make flight-full`. The
     samples are kept in `out/lh_geo_sessions/`.

   Both back up the old maps in `out/` (cfclient can import them). cfclient's multi-point setup (Lighthouse
   tab → *Start set up*, then *Export configuration* → `config/lighthouse.yaml`) is the same estimation
   with a GUI.

### 6.2 Check before flying (drone on the origin mark, motors off)

```bash
make flight-test
```
It runs every pre-flight check of `basic_flight.py` (section 5.1) and prints the start position, but never
starts the motors. On the origin mark the start position must be about **(0, 0, 0)**. For a longer noise
measurement: `python3 tools/lh_precision.py radio://0/80/2M/E7E7E7E702 --seconds 30` (std below 1 mm).

### 6.3 First real flight

Pre-flight checklist:
- [ ] battery charged, **USB unplugged**
- [ ] cfclient and `make hw` closed (only one program can use the Crazyradio)
- [ ] drone on the origin mark, ≥ 0.6 m free space in +x and +y (the square)
- [ ] flight area clear; someone ready to catch the drone

Then **one command** does everything else (section 5.1: battery, motor test, room map, Lighthouse, start
height) and only takes off if all of it passes:

```bash
make flight        # takeoff, hover 3 s, land
make flight-full   # the same plus the 0.5 m square (after a clean hover)
```

## 📋 7. Command reference

| Command (on the host) | What it does |
|---|---|
| `make build` | Build the image. Again after changing `infra/docker/`. |
| `make sim-only` | Start CrazySim (3D viewer) for `basic_flight.py`. Ctrl-C stops. |
| `make flight-sim` | Fly `basic_flight.py` (takeoff, square, land) in the simulator. |
| `make battery` | Battery %, voltage and charging state of every drone in `config/crazyflie_hw.yaml`. |
| `make flight-test` | Real drone: all pre-flight checks, motors never start. |
| `make flight` | Real drone: checks, takeoff, hover, land. |
| `make flight-full` | Real drone: the same plus the 0.5 m square. |
| `make sim` / `make hw` | Crazyswarm2 server (simulator / real drone) for the `ros2` commands of 5.2. Ctrl-C stops. |
| `make shell` | Bash in the container: `ros2`, `python3`, `cfclient`, `rviz2`. |
| `make test` | Automatic test: simulator (no viewer) + `basic_flight` must PASS. |
| `make versions` | Write the versions installed in the image into `VERSIONS.md`. |
| `make down` | Stop the container. |

The same targets work inside the container (e.g. `make flight` in `make shell`).

## 🩺 8. Troubleshooting

| Problem | Fix |
|---|---|
| `permission denied ... docker.sock` | You are not in the `docker` group yet: log out and in (or `newgrp docker`). |
| No 3D window | `glxinfo -B` in `make shell` must show your display and GPU. With X11 (not XWayland): `xhost +si:localuser:$USER`. |
| Viewer very slow | `glxinfo -B \| grep renderer`: `llvmpipe` means software rendering. NVIDIA: run `infra/host/setup.sh` again (installs the container toolkit). |
| `a simulator is already running` | Only one simulator at a time: stop `make sim`/`make sim-only` (Ctrl-C) before `make test` or another one. |
| `make flight-sim` hangs or `Connection refused` | Start `make sim-only` first and wait ~5 s. `make sim` (with the server) blocks it. |
| `ABORTED: Takeoff refused: USB is plugged in` | Unplug USB. On USB the battery voltage reads too high. |
| `ABORTED: Takeoff refused: LOW BATTERY` | Charge the battery (≥ 3.7 V at rest, `voltage_critical`). |
| `ABORTED: Lighthouse: a base station was missing` | A base station is off, blocked, or the drone is outside the area. Put the drone on the origin mark and try again. |
| Start position far from (0, 0, 0) on the origin mark, or it jumps | The room map does not fit (a base station moved?): make a new room map (6.1 step 5). |
| Lighthouse deck LED: **green** / **orange** / **orange blinking** | Position OK / no base station received / base stations received but geometry or calibration missing. |
| `ABORTED: Position estimate ... is outside the flight area` | The motors were stopped on purpose: the drone's map is wrong (it would fly the wrong way, e.g. into the ceiling). If the room map is new, make it again with `--solve` and more floor and flight-space points (6.1 step 5). |
| `ABORTED: Propeller test failed on motor(s) [n]` | Replace that motor's propeller (cracked, bent, loose) with one of the same type (A or B), and spin the motor by hand: it must turn freely. The failing motor also beeps 3 times. |
| `ABORTED: Battery test failed` | The battery cannot give enough current: swap in a charged battery from a drone that flies. |
| `ABORTED: Motors near full power ... but the drone does not lift` | Hardware: propellers cracked or on the wrong motors (each motor has its own spin direction), a stiff motor, or a weak battery (look at `pm.vbat` in the flight log in `out/`: it should stay above ~3.5 V when the motors start). |
| Drone drifts sideways in flight | Usually the geometry (see above). `make flight-test` must show both base stations and (0, 0, 0) on the mark. |
| Real drone: `connection Failed` | Crazyradio plugged in? cfclient and `make hw` closed? URI right in `config/crazyflie_hw.yaml`? |
| VS Code: `Import "cflib..." could not be resolved` | `cflib` lives in the container. Run `make vscode-libs` on the host once (again after `make build`). |
| Traceback with `ExternalShutdownException` after Ctrl-C | Normal: the Crazyswarm2 server prints it when it is stopped. |

## 📌 9. Versions and design decisions

All versions are pinned; see [VERSIONS.md](VERSIONS.md). The stack: ROS 2 Humble (Ubuntu 22.04 image),
Crazyswarm2 1.0.7 (apt, from a dated ROS snapshot), cflib 0.1.34, CrazySim (pinned commit, MuJoCo 3.17),
cfclient 2026.8.

<details>
<summary><b>Decisions that differ from the upstream instructions, and why</b></summary>

| Decision | Why |
|---|---|
| `basic_flight.py` uses cflib directly, not Crazyswarm2 | One drone needs no server; the script can read battery and Lighthouse data and run its own safety checks. |
| One room map copied to every drone (`config/lighthouse.yaml`) | Solving per drone from one spot re-guesses the mirror image each time; a wrong guess flew a drone into the ceiling (2026-11-03). One proven map, shared axes for all drones. |
| cflib from pip with `--no-deps`, numpy 1.26.4 | cflib ≥ 0.1.32 has the CrazySim UDP driver but asks for numpy 2; the ROS 2 message libraries are built for numpy 1.x. |
| cfclient in its own venv `/opt/cfclient` | cfclient needs numpy ≥ 2.2 and PyQt6. |
| No ROS package | One script does not need a package, a build step or a launch wrapper. The server starts with Crazyswarm2's own launch file. |
| One container for simulator and hardware | It mounts `/dev` so a Crazyradio or base station plugged in later appears without a restart; access is limited to USB (189) and USB-serial (166) devices. |
| CrazySim fetched shallow (depth 1) | The full history of one submodule (CMSIS) is several GB. Same files. |
| `infra/docker/crazysim-patches/0001`: `mj_forward()` before the first step | Upstream bug: with `--ground-effect` and no viewer, CrazySim crashes (`mj_ray: vector length is too small`). |
| `infra/docker/crazysim-patches/0002`: viewer optional (`CRAZYSIM_VIS=`) | The test runs without a display. With a virtual display (Xvfb) the viewer runs inside the physics loop and slows the simulation to 2 % of real time. |
| `infra/docker/crazysim-patches/0003`: orange trail of the drone's path in the 3D viewer | Shows where the drone actually flew. Drawn with the viewer's `user_scn` (drawing only, no effect on the physics); the trail clears after 100 000 segments (~1 km). |
| ROS apt packages from snapshots.ros.org | packages.ros.org keeps only the newest version, so exact versions cannot be pinned there. |

</details>

> [!CAUTION]
> The simulated firmware is a modified Crazyflie firmware for the PC. **Never flash it on a real Crazyflie.**
