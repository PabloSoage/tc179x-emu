#!/bin/sh
# Fingerprint of a run, to check that a speed change is bit-exact.
# Usage: sh tools/bitexact.sh BINARY IMAGE [STEPS]
# Runs the synced-engine bench twice (DSPR and PCP PRAM dumps) and prints one md5 per
# artefact: data RAM, PCP RAM, and the final report (registers, CAN, interrupts, last
# PCs) with timing lines removed. Two builds are equivalent when all three match.
set -e
BIN="$1"
IMG="$2"
STEPS="${3:-60000000}"
T="$(mktemp -d)"
ARGS="--flash $IMG \
  --steps $STEPS --wheel 0.8,0.2@800/45 \
  --cam-edges 178.6,218.6,358.6,498.6,538.6,678.6,718.6,38.6 --cam-toggle --cam-invert"
# shellcheck disable=SC2086
"$BIN" boot $ARGS --dump 0xD0000000..0xD0020000 "$T/dspr" 2>&1 \
  | grep -v -E '^dump:' >"$T/report"
# shellcheck disable=SC2086
"$BIN" boot $ARGS --dump 0xF0050000..0xF0058000 "$T/pram" >/dev/null 2>&1
for f in dspr pram report; do
  printf '%s %s\n' "$(md5sum <"$T/$f" | cut -c1-32)" "$f"
done
rm -rf "$T"
