#!/bin/sh
RC="$HOME/robot/robotctl --robot-socket /tmp/robotd.sock"
end=$(( $(date +%s) + ${1:-600} ))
while [ "$(date +%s)" -lt "$end" ]; do
    h=$($RC health 2>&1) || { echo "$(date +%T) health failed: $h" ; exit 1; }
    t=$(echo "$h" | sed -n 's/^ *motors *\([0-9]*\) °C max.*/\1/p')
    v=$(echo "$h" | sed -n 's/^ *battery *\([0-9.]*\) V.*/\1/p')
    c=$(echo "$h" | sed -n 's/^ *cpu *\([0-9]*\) °C.*/\1/p')
    echo "$(date +%T) motors ${t}C battery ${v}V cpu ${c}C"
    if [ -n "$t" ] && [ "$t" -gt 55 ]; then $RC robot relax; echo "RELAXED: motor ${t}C"; exit 0; fi
    if [ -n "$v" ] && awk "BEGIN{exit !($v < 5.6)}"; then $RC robot relax; echo "RELAXED: battery ${v}V"; exit 0; fi
    sleep 2
done
echo "guard finished (time limit), robot left as it was"
