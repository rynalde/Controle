SHELL := /bin/bash
.DEFAULT_GOAL := help
-include .env
export

ROS := source /opt/ros/$$ROS_DISTRO/setup.bash

help:
	@echo "make build    build the Docker image (once, and after changing infra/docker/)"
	@echo "make sim-only simulator (3D viewer) for src/basic_flight.py; Ctrl-C stops"
	@echo "make flight-sim   fly basic_flight (takeoff, square, land) in the simulator"
	@echo "make sim      simulator + Crazyswarm2 server, for ros2 commands; Ctrl-C stops"
	@echo "make hw       Crazyswarm2 server for the real Crazyflie (Crazyradio); Ctrl-C stops"
	@echo "make flight   run src/basic_flight.py (checks, takeoff, hover, land)"
	@echo "make flight-full  same, plus the 0.5 m square"
	@echo "make flight-test  run the pre-flight checks only (safe, no motors)"
	@echo "make battery  battery % of every drone in config/crazyflie_hw.yaml"
	@echo "make shell    bash in the container (ros2, cfclient, python3)"
	@echo "make vscode-libs  let VS Code (Pylance) find cflib/numpy (run on the host, once)"
	@echo "make test     automatic simulator test (no viewer)"
	@echo "make versions / make down"

build:
	docker compose build

down:
	docker compose down

ifeq ($(wildcard /.dockerenv),)
# On the host: start the container if needed and run the same target inside it.
shell:
	docker compose up -d && docker compose exec dev bash
# Pylance on the host cannot see the container's packages; give it a copy (.vscode/settings.json extraPaths).
vscode-libs:
	docker compose up -d && rm -rf .vscode/libs && mkdir -p .vscode/libs && \
	  for p in cflib numpy; do docker compose cp dev:/usr/local/lib/python3.10/dist-packages/$$p .vscode/libs/; done
sim sim-only hw flight flight-full flight-test flight-sim battery test versions:
	docker compose up -d && docker compose exec dev make $@
else
sim:
	bash tools/sim.sh

sim-only:
	bash tools/sim.sh --no-server

hw:
	$(ROS) && ros2 launch crazyflie launch.py crazyflies_yaml_file:=$(CURDIR)/config/crazyflie_hw.yaml \
	  backend:=cflib mocap:=False teleop:=False

flight:
	$(ROS) && python3 src/basic_flight.py

flight-full:
	$(ROS) && python3 src/basic_flight.py --full-trajectory

flight-test:
	$(ROS) && python3 src/basic_flight.py --fly-disable

flight-sim:
	python3 src/basic_flight.py --sim --full-trajectory

battery:
	python3 tools/battery.py

test:
	$(ROS) && python3 -m pytest tests -v -s

versions:
	bash tools/versions.sh
endif

.PHONY: help build down shell vscode-libs sim sim-only hw flight flight-full flight-test flight-sim battery test versions
