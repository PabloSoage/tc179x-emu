#!/bin/bash
# Host instructions and cycles per emulated step (needs Linux perf). A deterministic
# speed measure: instructions do not move with machine load, cycles do.
# usage: FW=image.hex sh tools/stepcost.sh BINARY...

ARGS="boot --flash ${FW:?set FW to your image} --steps 60000000 --wheel 0.8,0.2@800/45 --cam-edges 178.6,218.6,358.6,498.6,538.6,678.6,718.6,38.6 --cam-toggle --cam-invert"
for b in "$@"; do
  perf stat -x, -e instructions,cycles taskset -c ${CORE:-16} $b $ARGS 2>&1 >/dev/null | awk -F, -v n="$(basename $b)" '/instructions/{i=$1} /cycles/{c=$1} END {printf "%-10s %6.1f instr/step  %6.1f cycles/step  IPC %.2f\n", n, i/6e7, c/6e7, i/c}'
done
