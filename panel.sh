#!/usr/bin/env bash
# The one command to use after SSH-ing into the Pi:
#
#     ~/BengalSub_SAUVC/panel.sh            start the web panel (if not running) and show its console
#     ~/BengalSub_SAUVC/panel.sh stop       stop the panel (a run in progress is killed and disarmed)
#     ~/BengalSub_SAUVC/panel.sh restart    restart it (e.g. after git pull)
#     ~/BengalSub_SAUVC/panel.sh autostart  also start the panel at every boot (no SSH needed)
#     ~/BengalSub_SAUVC/panel.sh noautostart
#
# The panel runs inside tmux session "auv", so it and any run keep going when the
# SSH session drops. In the console: Ctrl-b d detaches (panel keeps running),
# Ctrl-C stops the panel. It makes the .venv and installs requirements.txt by
# itself when they are missing or changed. One-time system setup: ./setup.sh
set -euo pipefail

DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
SESSION=auv
PORT="${AUV_PANEL_PORT:-8080}"
PY="$DIR/.venv/bin/python"
cd "$DIR"

ensure_env() {
  if ! command -v tmux >/dev/null; then
    echo "tmux is missing: run ./setup.sh once (or: sudo apt install -y tmux)"; exit 1
  fi
  if [ ! -x "$PY" ]; then
    echo "creating .venv ..."
    python3 -m venv .venv || { echo "python3-venv missing: run ./setup.sh once"; exit 1; }
  fi
  local want have
  want="$(sha1sum requirements.txt | cut -d' ' -f1)"
  have="$(cat .venv/.requirements.sha1 2>/dev/null || true)"
  if [ "$want" != "$have" ]; then
    echo "installing requirements into .venv ..."
    if "$PY" -m pip install -q -U pip && "$PY" -m pip install -q -r requirements.txt; then
      echo "$want" > .venv/.requirements.sha1
    elif "$PY" -c "import pymavlink, serial, smbus2" 2>/dev/null; then
      echo "WARNING: pip install failed (no internet?); using the packages already in .venv"
    else
      echo "pip install failed and packages are missing: connect the Pi to the internet once"; exit 1
    fi
  fi
}

# The current crontab minus our line. Read fully before anything writes it.
other_cron_lines() { { crontab -l 2>/dev/null || true; } | { grep -v "panel.sh start" || true; }; }

running() { tmux has-session -t "$SESSION" 2>/dev/null; }

start() {
  ensure_env
  if running; then
    echo "panel already running (tmux session '$SESSION')"
  else
    # Restart the panel if it ever crashes; Ctrl-C (or ./panel.sh stop) ends it for good.
    tmux new-session -d -s "$SESSION" -c "$DIR" \
      "while true; do '$PY' '$DIR/panel.py' --port $PORT; code=\$?; [ \$code -eq 0 ] || [ \$code -eq 130 ] && break; echo 'panel exited ('\$code'), restarting in 2 s'; sleep 2; done; echo 'panel stopped. Enter closes this.'; read"
    sleep 1
    echo "panel started in tmux session '$SESSION'"
  fi
  for ip in $(hostname -I 2>/dev/null); do
    case "$ip" in *:*) ;; *) echo "  open  http://$ip:$PORT" ;; esac
  done
}

stop() {
  if running; then
    tmux send-keys -t "$SESSION" C-c
    for _ in $(seq 1 20); do
      sleep 0.5
      tmux capture-pane -p -t "$SESSION" | grep -q "panel stopped" && break
    done
    tmux kill-session -t "$SESSION" 2>/dev/null || true
    echo "panel stopped"
  else
    echo "panel not running"
  fi
}

case "${1:-}" in
  ""|start|attach)
    start
    if [ "${1:-}" != "start" ] && [ -t 0 ] && [ -z "${TMUX:-}" ]; then
      echo "showing the panel console: Ctrl-b d to leave it running"
      sleep 1
      exec tmux attach -t "$SESSION"
    fi ;;
  stop) stop ;;
  env) ensure_env ;;             # used by joystick.sh: make/update the .venv only
  restart) stop; start ;;
  autostart)
    line="@reboot $DIR/panel.sh start >/tmp/auv_panel_boot.log 2>&1"
    # (crontab -l fails when there is no crontab yet, and grep -v fails on no lines: both fine)
    keep="$(other_cron_lines)"
    { [ -n "$keep" ] && echo "$keep"; echo "$line"; } | crontab -
    echo "the panel now starts at boot (crontab: $line)" ;;
  noautostart)
    keep="$(other_cron_lines)"
    { [ -n "$keep" ] && echo "$keep"; true; } | crontab -
    echo "boot start removed" ;;
  *) sed -n '2,13p' "$0"; exit 1 ;;
esac
