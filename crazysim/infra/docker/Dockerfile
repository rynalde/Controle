# syntax=docker/dockerfile:1.7
# One image for everything: ROS 2 + Crazyswarm2 + cflib + CrazySim (simulator) + cfclient (GUI).
ARG ROS_DISTRO=humble
ARG ROS_BASE_DIGEST=sha256:d9bcf2e6f72df127fdee07048c2e87b1b4b9a59a74af0592f4489fc2844aa855
FROM ros:${ROS_DISTRO}-ros-base@${ROS_BASE_DIGEST}
ARG ROS_DISTRO
ARG ROS_SNAPSHOT=2026-10-12
ARG USER_UID=1000
ARG USER_GID=1000
ARG PLUGDEV_GID=46
ARG DIALOUT_GID=20
ARG CFLIB_VERSION=0.1.34
ARG CRAZYSIM_COMMIT=3ec8b55da4bff887da542a9f314da825460e65be
ENV DEBIAN_FRONTEND=noninteractive \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    CRAZYSIM_DIR=/opt/CrazySim/crazyflie-firmware
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# Keep apt downloads in the BuildKit cache mount.
RUN rm -f /etc/apt/apt.conf.d/docker-clean \
 && echo 'Binary::apt::APT::Keep-Downloaded-Packages "true";' > /etc/apt/apt.conf.d/keep-cache

# Pin all ROS packages to one snapshot of packages.ros.org (key 4B63CF8FDE49746E98FA01DDAD19BAB3CBF125EA).
COPY infra/docker/ros-snapshots.asc /usr/share/keyrings/ros-snapshots.asc
RUN rm -f /etc/apt/sources.list.d/ros2* \
 && echo "deb [signed-by=/usr/share/keyrings/ros-snapshots.asc] http://snapshots.ros.org/${ROS_DISTRO}/${ROS_SNAPSHOT}/ubuntu $(. /etc/os-release && echo $VERSION_CODENAME) main" \
    > /etc/apt/sources.list.d/ros2-snapshot.list

# Build tools (CrazySim), OpenGL/X11/Qt runtime (MuJoCo viewer, rviz2, cfclient), Crazyswarm2 (binary
# install, docs2/installation.rst; the docs glob ros-<distro>-crazyflie* would also pull -dbgsym packages).
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && apt-get install -y --no-install-recommends \
      git build-essential cmake pkg-config python3-dev python3-pip python3-venv python-is-python3 curl ca-certificates sudo \
      libgl1 libegl1 libglx-mesa0 libgl1-mesa-dri libxrandr2 libxinerama1 libxcursor1 libxi6 libxkbcommon0 mesa-utils \
      libxcb-xinerama0 libxcb-cursor0 libxcb-icccm4 libxcb-image0 libxcb-keysyms1 libxcb-randr0 \
      libxcb-render-util0 libxcb-shape0 libxcb-xkb1 libxkbcommon-x11-0 libdbus-1-3 libfontconfig1 libglib2.0-0 \
      ros-${ROS_DISTRO}-crazyflie ros-${ROS_DISTRO}-crazyflie-description ros-${ROS_DISTRO}-crazyflie-examples \
      ros-${ROS_DISTRO}-crazyflie-interfaces ros-${ROS_DISTRO}-crazyflie-py ros-${ROS_DISTRO}-crazyflie-server-cpp \
      ros-${ROS_DISTRO}-crazyflie-server-py ros-${ROS_DISTRO}-crazyflie-sim \
      ros-${ROS_DISTRO}-motion-capture-tracking ros-${ROS_DISTRO}-tf-transformations ros-${ROS_DISTRO}-rviz2

# User "dev" with the host UID/GID, in groups with the host plugdev and serial GIDs.
RUN (userdel -r ubuntu 2>/dev/null || true) \
 && (getent group ${USER_GID} >/dev/null || groupadd -g ${USER_GID} dev) \
 && for gid in ${PLUGDEV_GID} ${DIALOUT_GID}; do getent group $gid >/dev/null || groupadd -g $gid host$gid; done \
 && useradd -m -s /bin/bash -u ${USER_UID} -g ${USER_GID} \
      -G "$(getent group ${PLUGDEV_GID} | cut -d: -f1),$(getent group ${DIALOUT_GID} | cut -d: -f1)" dev \
 && echo 'dev ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/dev \
 && echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /home/dev/.bashrc

# Python packages. cflib >= 0.1.32 has the CrazySim UDP driver (commit 99ad0e3 is an ancestor of
# tag 0.1.34). --no-deps: cflib asks for numpy~=2.2, which the ROS message bindings cannot load.
COPY infra/docker/requirements.txt /tmp/requirements.txt
RUN --mount=type=cache,target=/root/.cache/pip \
    pip3 install -r /tmp/requirements.txt \
 && pip3 install --no-deps cflib==${CFLIB_VERSION} \
 && python3 -c "import cflib.crtp.udpdriver"

# cfclient in its own venv: it needs numpy >= 2.2 and PyQt6.
COPY infra/docker/requirements-cfclient.txt /tmp/requirements-cfclient.txt
RUN --mount=type=cache,target=/root/.cache/pip \
    python3 -m venv /opt/cfclient \
 && /opt/cfclient/bin/pip install -r /tmp/requirements-cfclient.txt \
 && ln -s /opt/cfclient/bin/cfclient /usr/local/bin/cfclient

# CrazySim (SITL firmware + MuJoCo backend) with the patches in infra/docker/crazysim-patches/. Same result as
# "git clone --recursive" + checkout, but shallow: the full CMSIS_5 history alone is several GB.
COPY infra/docker/crazysim-patches/ /tmp/lcp-patches
RUN git init -q /opt/CrazySim && cd /opt/CrazySim \
 && git remote add origin https://github.com/gtfactslab/CrazySim.git \
 && git fetch -q --depth 1 origin ${CRAZYSIM_COMMIT} && git checkout -q FETCH_HEAD \
 && git submodule update --init --recursive --depth 1 \
 && cd crazyflie-firmware \
 && git -C tools/crazyflie-simulation submodule update --init --depth 1 simulator_files/mujoco/drone-models \
 && git -C tools/crazyflie-simulation apply /tmp/lcp-patches/*.patch \
 && mkdir -p sitl_make/build && cd sitl_make/build && cmake .. \
 && make -j"$(nproc)" cf2 \
 && chown -R dev:${USER_GID} /opt/CrazySim

USER dev
WORKDIR /workspace
