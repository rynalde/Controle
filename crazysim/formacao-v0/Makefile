SHELL := /bin/bash
.DEFAULT_GOAL := help
-include .env
export

LH_FILE := config/lighthouse/lh_system.yaml
ROS_ENV := source /opt/ros/$$ROS_DISTRO/setup.bash && source ros2_ws/install/setup.bash
SWARM_IMPORT := cfcli swarm config import config/swarm/lcp.yaml --id lcp --force
LAW ?= vs
LH ?= 0

help:
	@echo "Host:      build build-firmware dev shell hw-shell ci"
	@echo "Any:       test-unit test-bindings test-sitl test versions (run in the ci/dev container)"
	@echo "Simulator: sim LAW=vs|lf|consensus LH=0|1   (MuJoCo viewer on your display)"
	@echo "Hardware:  radio-scan lh-check lh-write (run in the hw container; ask before using)"

########## host targets ##########
build:
	docker compose build dev ci

build-firmware:
	docker buildx build -f docker/Dockerfile --target firmware \
	  --build-arg ROS_DISTRO=$(ROS_DISTRO) --build-arg ROS_BASE_DIGEST=$(ROS_BASE_DIGEST) \
	  --build-arg ROS_SNAPSHOT=$(ROS_SNAPSHOT) -t lcp-crazyflie:$(ROS_DISTRO)-firmware .

dev:
	docker compose up -d dev

shell:
	docker compose exec dev bash

hw-shell:
	docker compose --profile hardware run --rm hw bash

ci:
	docker compose run --rm ci

ifeq ($(wildcard /.dockerenv),)
########## on the host: run the target in a container ##########
test-unit test-bindings test-sitl test ws:
	docker compose run --rm ci make $@
versions:
	docker compose run --rm dev make $@
sim:
	docker compose run --rm dev make $@ LAW=$(LAW) LH=$(LH)
radio-scan lh-check lh-write:
	docker compose --profile hardware run --rm hw make $@
else
########## in the container ##########
ws:
	cd ros2_ws && source /opt/ros/$$ROS_DISTRO/setup.bash && colcon build --symlink-install

test-unit:
	python3 -m pytest tests/unit -v

test-bindings: ws
	$(ROS_ENV) && python3 -m pytest tests/bindings -v -s

test-sitl: ws
	$(ROS_ENV) && python3 -m pytest tests/sitl -v -s

test: test-unit test-bindings test-sitl

versions:
	bash scripts/versions.sh

sim: ws
	$(ROS_ENV) && python3 scripts/sitl_run.py --law $(LAW) $(if $(filter 1,$(LH)),--lh-model)

# Radio traffic to the real Crazyflies. No motors.
radio-scan:
	$(SWARM_IMPORT) && cfcli swarm scan --swarm lcp

lh-check:
	$(SWARM_IMPORT) && cfcli swarm lh check --swarm lcp -i $(LH_FILE)

lh-write:
	@! grep -q PLACEHOLDER $(LH_FILE) || { echo "$(LH_FILE) is still the placeholder; export it from cfclient first"; exit 1; }
	$(SWARM_IMPORT) && cfcli swarm lh write --swarm lcp -i $(LH_FILE)
endif

.PHONY: sim help build build-firmware dev shell hw-shell ci ws test-unit test-bindings test-sitl test versions radio-scan lh-check lh-write
