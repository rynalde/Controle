# syntax=docker/dockerfile:1.7
# Stages: cfcli (builder) -> base -> ci | dev ; firmware (optional, build with: make build-firmware)
ARG ROS_DISTRO=humble
ARG ROS_BASE_DIGEST=sha256:d9bcf2e6f72df127fdee07048c2e87b1b4b9a59a74af0592f4489fc2844aa855

########## cfcli: release binary (noble) or same tag built from source (jammy) ##########
FROM ros:${ROS_DISTRO}-ros-base@${ROS_BASE_DIGEST} AS cfcli
ARG CFCLI_VERSION=0.18.0
ARG CFCLI_COMMIT=5e5917b987c741865d564d81362b88af927128b0
ARG CFCLI_SHA256=273c6b19f1b94b1b3c1d504f2782fcabcb310b78a17af6436a78e043e98bd106
ARG RUST_VERSION=1.99.1
ARG RUSTUP_SHA256=5be191e8c70a5007074254cb74d78dbfdd25cd5a61c27de7b8e5410122ec24f4
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
# The release binary needs glibc >= 2.39 (Ubuntu 24.04). Ubuntu 22.04 has 2.35, so there we build it.
RUN --mount=type=cache,target=/root/.cargo/registry \
    set -e; \
    apt-get update && apt-get install -y --no-install-recommends curl ca-certificates git; \
    if [ "$(ldd --version | head -1 | grep -oE '[0-9]+\.[0-9]+$' | tr -d .)" -ge 239 ]; then \
      curl -fsSLo /tmp/cfcli.tgz https://github.com/bitcraze/cfcli/releases/download/${CFCLI_VERSION}/cfcli-x86_64-unknown-linux-gnu.tar.gz; \
      echo "${CFCLI_SHA256}  /tmp/cfcli.tgz" | sha256sum -c; \
      tar -xzf /tmp/cfcli.tgz -C /usr/local/bin cfcli; \
    else \
      apt-get install -y --no-install-recommends pkg-config libudev-dev; \
      curl -fsSLo /tmp/rustup-init https://static.rust-lang.org/rustup/archive/1.29.2/x86_64-unknown-linux-gnu/rustup-init; \
      echo "${RUSTUP_SHA256}  /tmp/rustup-init" | sha256sum -c; \
      chmod +x /tmp/rustup-init && /tmp/rustup-init -y --profile minimal --default-toolchain ${RUST_VERSION}; \
      git clone --depth 1 --branch ${CFCLI_VERSION} https://github.com/bitcraze/cfcli.git /tmp/cfcli; \
      test "$(git -C /tmp/cfcli rev-parse HEAD)" = "${CFCLI_COMMIT}"; \
      cd /tmp/cfcli && /root/.cargo/bin/cargo build --release --locked; \
      install -m 0755 target/release/cfcli /usr/local/bin/cfcli; \
    fi; \
    /usr/local/bin/cfcli --version

########## base ##########
FROM ros:${ROS_DISTRO}-ros-base@${ROS_BASE_DIGEST} AS base
ARG ROS_DISTRO
ARG ROS_SNAPSHOT=2026-10-12
ARG WITH_GAZEBO=false
ARG USER_UID=1000
ARG USER_GID=1000
ARG PLUGDEV_GID=46
ARG DIALOUT_GID=20
ARG CFLIB_VERSION=0.1.34
ARG CF_BINDINGS_TAG=2025.02
ARG CF_BINDINGS_COMMIT=16c5630707e92830dcd16455a57b5560e5838735
ARG CRAZYSIM_COMMIT=3ec8b55da4bff887da542a9f314da825460e65be
ENV DEBIAN_FRONTEND=noninteractive \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    CF_BINDINGS_DIR=/opt/cf-bindings/crazyflie-firmware \
    CRAZYSIM_DIR=/opt/CrazySim/crazyflie-firmware
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# Keep apt downloads in the BuildKit cache mount.
RUN rm -f /etc/apt/apt.conf.d/docker-clean \
 && echo 'Binary::apt::APT::Keep-Downloaded-Packages "true";' > /etc/apt/apt.conf.d/keep-cache

# Pin all ROS packages to one snapshot of packages.ros.org (key 4B63CF8FDE49746E98FA01DDAD19BAB3CBF125EA).
COPY docker/ros-snapshots.asc /usr/share/keyrings/ros-snapshots.asc
RUN rm -f /etc/apt/sources.list.d/ros2* \
 && echo "deb [signed-by=/usr/share/keyrings/ros-snapshots.asc] http://snapshots.ros.org/${ROS_DISTRO}/${ROS_SNAPSHOT}/ubuntu $(. /etc/os-release && echo $VERSION_CODENAME) main" \
    > /etc/apt/sources.list.d/ros2-snapshot.list

# Build tools + Crazyswarm2 (binary install, docs2/installation.rst). The docs glob
# ros-<distro>-crazyflie* would also pull the -dbgsym packages, so the packages are listed.
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && apt-get install -y --no-install-recommends \
      git build-essential cmake pkg-config swig python3-dev python3-pip python-is-python3 \
      libusb-1.0-0-dev libboost-program-options-dev gcc-arm-none-eabi curl ca-certificates sudo \
      libgl1 libegl1 libglx-mesa0 libgl1-mesa-dri libxrandr2 libxinerama1 libxcursor1 libxi6 libxkbcommon0 \
      ros-${ROS_DISTRO}-crazyflie ros-${ROS_DISTRO}-crazyflie-description ros-${ROS_DISTRO}-crazyflie-examples \
      ros-${ROS_DISTRO}-crazyflie-interfaces ros-${ROS_DISTRO}-crazyflie-py ros-${ROS_DISTRO}-crazyflie-server-cpp \
      ros-${ROS_DISTRO}-crazyflie-server-py ros-${ROS_DISTRO}-crazyflie-sim \
      ros-${ROS_DISTRO}-motion-capture-tracking ros-${ROS_DISTRO}-tf-transformations

# Optional Gazebo backend. The CrazySim plugin accepts gz-sim 7 (Garden, EOL) or 8 (Harmonic).
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    if [ "${WITH_GAZEBO}" = true ]; then \
      curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
      && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(. /etc/os-release && echo $VERSION_CODENAME) main" \
         > /etc/apt/sources.list.d/gazebo-stable.list \
      && apt-get update && apt-get install -y --no-install-recommends gz-harmonic; \
    fi

# User "dev" with the host UID/GID, in groups with the host plugdev and serial GIDs.
RUN (userdel -r ubuntu 2>/dev/null || true) \
 && (getent group ${USER_GID} >/dev/null || groupadd -g ${USER_GID} dev) \
 && for gid in ${PLUGDEV_GID} ${DIALOUT_GID}; do getent group $gid >/dev/null || groupadd -g $gid host$gid; done \
 && useradd -m -s /bin/bash -u ${USER_UID} -g ${USER_GID} \
      -G "$(getent group ${PLUGDEV_GID} | cut -d: -f1),$(getent group ${DIALOUT_GID} | cut -d: -f1)" dev \
 && echo 'dev ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/dev

# Python packages. cflib >= 0.1.32 has the CrazySim UDP driver (commit 99ad0e3 is an ancestor of
# tag 0.1.34). --no-deps: cflib asks for numpy~=2.2, which the ROS message bindings cannot load.
COPY docker/requirements.txt /tmp/requirements.txt
RUN --mount=type=cache,target=/root/.cache/pip \
    pip3 install -r /tmp/requirements.txt \
 && pip3 install --no-deps cflib==${CFLIB_VERSION} \
 && python3 -c "import cflib.crtp.udpdriver"

# Firmware Python bindings at the release Crazyswarm2 lists as tested (separate folder).
RUN git clone --branch ${CF_BINDINGS_TAG} --single-branch --depth 1 --recursive --shallow-submodules \
      https://github.com/bitcraze/crazyflie-firmware.git ${CF_BINDINGS_DIR} \
 && test "$(git -C ${CF_BINDINGS_DIR} rev-parse HEAD)" = "${CF_BINDINGS_COMMIT}" \
 && cd ${CF_BINDINGS_DIR} && make cf2_defconfig && make bindings_python \
 && chown -R dev:${USER_GID} /opt/cf-bindings

# CrazySim (SITL firmware + MuJoCo backend) with the LCP patches. Same result as
# "git clone --recursive" + checkout, but shallow: the full CMSIS_5 history alone is several GB.
COPY sim/patches /tmp/lcp-patches
RUN git init -q /opt/CrazySim && cd /opt/CrazySim \
 && git remote add origin https://github.com/gtfactslab/CrazySim.git \
 && git fetch -q --depth 1 origin ${CRAZYSIM_COMMIT} && git checkout -q FETCH_HEAD \
 && git submodule update --init --recursive --depth 1 \
 && cd crazyflie-firmware \
 && git -C tools/crazyflie-simulation submodule update --init --depth 1 simulator_files/mujoco/drone-models \
 && git -C tools/crazyflie-simulation apply /tmp/lcp-patches/*.patch \
 && cp /tmp/lcp-patches/lh_error_model.py tools/crazyflie-simulation/simulator_files/mujoco/ \
 && mkdir -p sitl_make/build && cd sitl_make/build && cmake .. \
 && if [ "${WITH_GAZEBO}" = true ]; then make all; else make -j"$(nproc)" cf2; fi \
 && chown -R dev:${USER_GID} /opt/CrazySim

COPY --from=cfcli /usr/local/bin/cfcli /usr/local/bin/cfcli
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh && echo 'source /entrypoint.sh' >> /home/dev/.bashrc
WORKDIR /workspace
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]

########## firmware (optional): real-Crazyflie firmware toolchain check ##########
FROM base AS firmware
ARG CF_FIRMWARE_TAG=2026.08
ARG CF_FIRMWARE_COMMIT=54f31e243a0b28b67efef5ba20dbb6d9890a5478
RUN git clone --branch ${CF_FIRMWARE_TAG} --single-branch --depth 1 --recursive --shallow-submodules \
      https://github.com/bitcraze/crazyflie-firmware.git /opt/crazyflie-firmware \
 && test "$(git -C /opt/crazyflie-firmware rev-parse HEAD)" = "${CF_FIRMWARE_COMMIT}" \
 && cd /opt/crazyflie-firmware && make cf2_defconfig \
 && cd examples/app_peer_to_peer && make cf2_defconfig && make -j"$(nproc)" \
 && ls -l build/cf2.bin

########## ci: no GUI tools; CrazySim runs without its viewer (sim/patches/0002) ##########
FROM base AS ci
ENV MPLBACKEND=Agg LCP_LOCALHOST=1
USER dev
CMD ["make", "test"]

########## dev: base + rviz2 + cfclient + Qt/X11 libraries ##########
FROM base AS dev
ARG ROS_DISTRO
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-rviz2 python3-venv \
      libxcb-xinerama0 libxcb-cursor0 libxcb-icccm4 libxcb-image0 libxcb-keysyms1 libxcb-randr0 \
      libxcb-render-util0 libxcb-shape0 libxcb-xkb1 libxkbcommon-x11-0 libdbus-1-3 libfontconfig1 \
      libglib2.0-0 mesa-utils
COPY docker/requirements-cfclient.txt /tmp/requirements-cfclient.txt
RUN --mount=type=cache,target=/root/.cache/pip \
    python3 -m venv /opt/cfclient \
 && /opt/cfclient/bin/pip install -r /tmp/requirements-cfclient.txt \
 && ln -s /opt/cfclient/bin/cfclient /usr/local/bin/cfclient
USER dev
