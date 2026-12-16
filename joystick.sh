#!/usr/bin/env bash
# Manual joystick driving (surge, sway, yaw; no depth) on port 8090:
#
#     ~/BengalSub_SAUVC/joystick.sh          start it (if not running) and show its console
#     ~/BengalSub_SAUVC/joystick.sh stop     stop it (disarms and releases the Pixhawk)
#     ~/BengalSub_SAUVC/joystick.sh restart  restart it (e.g. after git pull)
#     ~/BengalSub_SAUVC/joystick.sh sim      start it with a pretend vehicle (no Pixhawk)
#
# Runs in tmux session "auvjoy", next to the 8080 panel ("auv"). Both can run at
# once; only one of them holds the Pixhawk port at a time (CONNECT / RELEASE).
# Ctrl-b d leaves it running; Ctrl-C stops it.
set -euo pipefail

DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
SESSION=auvjoy
PORT="${AUV_JOY_PORT:-8090}"
PY="$DIR/.venv/bin/python"
cd "$DIR"

running() { tmux has-session -t "$SESSION" 2>/dev/null; }

start() {
  "$DIR/panel.sh" env
  if running; then
    echo "joystick panel already running (tmux session '$SESSION')"
  else
    tmux new-session -d -s "$SESSION" -c "$DIR" \
      "'$PY' '$DIR/joystick.py' --port $PORT ${1:-}; echo 'joystick panel stopped. Enter closes this.'; read"
    sleep 1
    echo "joystick panel started in tmux session '$SESSION'"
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
      tmux capture-pane -p -t "$SESSION" | grep -q "joystick panel stopped" && break
    done
    tmux kill-session -t "$SESSION" 2>/dev/null || true
    echo "joystick panel stopped"
  else
    echo "joystick panel not running"
  fi
}

attach() {
  if [ -t 0 ] && [ -z "${TMUX:-}" ]; then
    echo "showing the joystick console: Ctrl-b d to leave it running"
    sleep 1
    exec tmux attach -t "$SESSION"
  fi
}

case "${1:-}" in
  ""|attach) start; attach ;;
  start) start ;;
  sim) stop >/dev/null; start --sim; attach ;;
  stop) stop ;;
  restart) stop; start ;;
  *) sed -n '2,11p' "$0"; exit 1 ;;
esac
