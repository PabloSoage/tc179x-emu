#!/bin/bash
# Host instructions and cycles per emulated step (needs Linux perf and taskset). A
# deterministic speed measure: instructions do not move with machine load, cycles do.
# Usage: STEPS=60000000 tools/stepcost.sh "BINARY..." <boot arguments for your image>
# e.g.   tools/stepcost.sh "old/tc179x new/tc179x" --flash my-dump.hex --steps 60000000
# CORE picks the CPU to pin to (default 16).
set -e
BINS="$1"
shift
STEPS="${STEPS:-60000000}"
for b in $BINS; do
  perf stat -x, -e instructions,cycles taskset -c "${CORE:-16}" "$b" boot "$@" 2>&1 >/dev/null \
    | awk -F, -v n="$b" -v s="$STEPS" '/instructions/{i=$1} /cycles/{c=$1}
      END {printf "%-30s %6.1f instr/step  %6.1f cycles/step  IPC %.2f\n", n, i/s, c/s, i/c}'
done
