#!/bin/sh
# One command: start if needed -> check -> get up -> walk (default 5 seconds).
set -eu
base=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
exec python3 "$base/stand_walk.py" --start --walk-seconds 20 "$@"
