#!/usr/bin/env bash
# One-time setup of the Raspberry Pi (Ubuntu or Raspberry Pi OS). Safe to run again.
#   cd ~/BengalSub_SAUVC && ./setup.sh
# Installs tmux / venv / i2c-tools, gives your user serial + I2C access, stops
# ModemManager grabbing the Pixhawk, makes .venv with requirements.txt, and
# optionally starts the web panel at every boot. Then: ./panel.sh
set -euo pipefail
DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
cd "$DIR"
ME="$(id -un)"

echo "== packages"
sudo apt-get update -qq
sudo apt-get install -y -qq git tmux python3-venv python3-pip i2c-tools socat

echo "== serial (dialout) and I2C access for $ME"
NEED_RELOGIN=0
for g in dialout i2c; do
  if getent group "$g" >/dev/null && ! id -nG "$ME" | tr ' ' '\n' | grep -qx "$g"; then
    sudo usermod -aG "$g" "$ME"; NEED_RELOGIN=1; echo "added $ME to $g"
  fi
done

echo "== ModemManager (grabs /dev/ttyACM* and garbles MAVLink)"
if systemctl list-unit-files 2>/dev/null | grep -q '^ModemManager'; then
  sudo systemctl disable --now ModemManager || true
fi

echo "== Python .venv"
[ -x .venv/bin/python ] || python3 -m venv .venv
.venv/bin/python -m pip install -q -U pip
.venv/bin/python -m pip install -q -r requirements.txt
sha1sum requirements.txt | cut -d' ' -f1 > .venv/.requirements.sha1

echo "== offline tests"
.venv/bin/python -m unittest discover -s tests 2>&1 | tail -3

if [ -t 0 ]; then
  read -r -p "Start the web panel automatically at every boot? [y/N] " a
  case "$a" in y|Y|yes|Yes|YES) ./panel.sh autostart || echo "WARNING: could not set up the boot start" ;; esac
fi

echo
echo "Done."
[ "$NEED_RELOGIN" = 1 ] && echo "Log out and back in (or reboot) once, so the new groups apply."
echo "From now on, after SSH:   ~/BengalSub_SAUVC/panel.sh"
echo "Starting it now ..."
./panel.sh start || true
