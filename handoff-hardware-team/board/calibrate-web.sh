#!/bin/sh
# Board-local web UI. Foreground by default; Ctrl+C releases the claimed servos.
set -eu
cd "$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)"
exec python3 -B ./calibration_web.py "$@"
