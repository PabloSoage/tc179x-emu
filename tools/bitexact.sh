#!/bin/sh
# Fingerprint of a run, to check that a speed change is bit-exact.
# Usage: sh tools/bitexact.sh BINARY <boot arguments for your image>
# e.g.   sh tools/bitexact.sh target/release/tc179x --flash my-dump.hex --steps 60000000
# Runs twice (DSPR and PCP PRAM dumps) and prints one md5 per artefact: data RAM, PCP
# RAM, and the final report (registers, CAN, interrupts, last PCs). Two builds are
# equivalent when all three match.
set -e
BIN="$1"
shift
T="$(mktemp -d)"
"$BIN" boot "$@" --dump 0xD0000000..0xD0020000 "$T/dspr" 2>&1 \
  | grep -v -E '^dump:' >"$T/report"
"$BIN" boot "$@" --dump 0xF0050000..0xF0058000 "$T/pram" >/dev/null 2>&1
for f in dspr pram report; do
  printf '%s %s\n' "$(md5sum <"$T/$f" | cut -c1-32)" "$f"
done
rm -rf "$T"
