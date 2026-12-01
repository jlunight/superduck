#!/bin/sh
set -eu
cd "$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
cfg="${1:-walk-p3}"
label="${2:-S1}"
seconds="${3:-5}"
sock=/tmp/robotd.sock
case "$cfg" in ''|*[!a-zA-Z0-9_-]*) echo "invalid configuration name" >&2; exit 2;; esac
[ -f "robotd-$cfg.toml" ] || { echo "missing configuration: robotd-$cfg.toml" >&2; exit 2; }
# Preserve the original explicit restart behaviour of this test command.
pkill -x guard.sh 2>/dev/null || true
pkill -x robotd 2>/dev/null || true
sleep 1
./run.sh "$cfg" || { echo "STARTUP FAILED, init and policy not run" >&2; exit 1; }
# One init, then wait for completion. Repeated init messages are not proof of success.
offset=$(wc -c < robotd.log)
if ! ./robotctl --robot-socket "$sock" robot init; then
    echo "INIT command failed, policy not run; see $PWD/robotd.log" >&2
    exit 1
fi
if ! python3 robot_ready.py home --socket "$sock" --log "$PWD/robotd.log" --offset "$offset" --timeout "${ROBOT_INIT_TIMEOUT:-10}"; then
    ./robotctl --robot-socket "$sock" robot relax --yes || true
    echo "INIT FAILED, policy not run" >&2
    exit 1
fi
# A watcher failure must propagate; never print a successful run after it aborted.
python3 stand_run.py "$label" "$seconds"
./robotctl --robot-socket "$sock" health | sed -n '1,7p'
grep -a -E 'fall|limp|torque|enable' robotd.log | tail -6 | cut -c1-180 || true
setsid nohup ./guard.sh 600 > guard.log 2>&1 < /dev/null &
