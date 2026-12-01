#!/bin/sh
set -eu
cfg="${1:-walk-p3}"
cd "$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
sock=/tmp/robotd.sock
case "$cfg" in ''|*[!a-zA-Z0-9_-]*) echo "invalid configuration name: $cfg" >&2; exit 2;; esac
[ -f "robotd-$cfg.toml" ] || { echo "missing configuration: $PWD/robotd-$cfg.toml" >&2; exit 2; }
if pgrep -x robotd >/dev/null; then echo "robotd already running (pid $(pgrep -x robotd)); stop it first" >&2; exit 1; fi
# Keep the previous failure log available for diagnosis.
[ ! -f robotd.log ] || cp -p robotd.log "robotd.log.previous-$(date +%Y%m%d-%H%M%S)-$$"
ORT_DYLIB_PATH="$PWD/lib/libonnxruntime.so" setsid nohup ./robotd --socket "$sock" \
    --params "$PWD/robotd-$cfg.toml" > "$PWD/robotd.log" 2>&1 < /dev/null &
pid=$!
printf '%s\n' "$pid" > robotd.pid
if ! python3 robot_ready.py bus --socket "$sock" --log "$PWD/robotd.log" --timeout "${ROBOT_START_TIMEOUT:-20}"; then
    # Only terminate the process created by this invocation; no queued init can run later.
    kill "$pid" 2>/dev/null || true
    wait "$pid" 2>/dev/null || true
    rm -f robotd.pid
    exit 1
fi
printf 'robotd ready (pid %s), socket %s\n' "$pid" "$sock"
