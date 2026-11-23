#!/usr/bin/env bash
# Host setup: Docker Engine, udev rules, groups, .env.
# Run once on the host (not in the container):  bash infra/host/setup.sh
set -euo pipefail
cd "$(dirname "$0")/../.."  # repository root

# 1. Docker Engine + Compose plugin (https://docs.docker.com/engine/install/ubuntu/)
if ! command -v docker >/dev/null || ! docker compose version >/dev/null 2>&1; then
  if ! command -v apt-get >/dev/null; then
    echo "Docker is missing and this is not Ubuntu. Install Docker Engine + Compose with your distro's packages." >&2
    exit 1
  fi
  sudo apt-get update
  sudo apt-get install -y ca-certificates curl
  sudo install -m 0755 -d /etc/apt/keyrings
  sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
  sudo chmod a+r /etc/apt/keyrings/docker.asc
  sudo tee /etc/apt/sources.list.d/docker.sources >/dev/null <<EOF
Types: deb
URIs: https://download.docker.com/linux/ubuntu
Suites: $(. /etc/os-release && echo "${UBUNTU_CODENAME:-$VERSION_CODENAME}")
Components: stable
Architectures: $(dpkg --print-architecture)
Signed-By: /etc/apt/keyrings/docker.asc
EOF
  sudo apt-get update
  sudo apt-get install -y docker-ce docker-ce-cli containerd.io docker-buildx-plugin docker-compose-plugin
fi
sudo systemctl enable --now docker
getent group docker | grep -qw "$USER" || sudo usermod -aG docker "$USER"

# 2. udev rules (the container has no udev; the rules must live on the host)
sudo install -m 0644 infra/host/99-bitcraze.rules /etc/udev/rules.d/99-bitcraze.rules

# 3. Groups: plugdev for the Crazyradio/Crazyflie USB, serial group for the base station USB port.
# Ubuntu uses "dialout" for ttyACM*; Arch-based hosts use "uucp".
getent group plugdev >/dev/null || sudo groupadd plugdev
SERIAL_GROUP=dialout
getent group dialout >/dev/null || SERIAL_GROUP=uucp
sudo usermod -aG "plugdev,$SERIAL_GROUP" "$USER"

# 4. Reload udev rules
sudo udevadm control --reload-rules
sudo udevadm trigger

# 5. .env with the numeric IDs
[ -f .env ] || cp .env.example .env
set_env() { if grep -q "^$1=" .env; then sed -i "s|^$1=.*|$1=$2|" .env; else echo "$1=$2" >> .env; fi; }

# 6. NVIDIA GPU in the containers (only if the NVIDIA driver is installed)
if command -v nvidia-smi >/dev/null; then
  if ! command -v nvidia-ctk >/dev/null; then
    if command -v pacman >/dev/null; then sudo pacman -S --needed --noconfirm nvidia-container-toolkit
    else echo "Install the NVIDIA Container Toolkit first:" \
      "https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html" >&2; exit 1; fi
  fi
  sudo nvidia-ctk runtime configure --runtime=docker
  sudo systemctl restart docker
  set_env COMPOSE_FILE compose.yaml:compose.nvidia.yaml
fi
set_env USER_UID "$(id -u)"
set_env USER_GID "$(id -g)"
set_env PLUGDEV_GID "$(getent group plugdev | cut -d: -f3)"
set_env DIALOUT_GID "$(getent group "$SERIAL_GROUP" | cut -d: -f3)"

echo "--- check"
ls -l /etc/udev/rules.d/99-bitcraze.rules
grep -E '^(USER_UID|USER_GID|PLUGDEV_GID|DIALOUT_GID)=' .env
docker --version && docker compose version
echo "Log out and in again (or reboot) so the docker/plugdev/$SERIAL_GROUP groups apply."
