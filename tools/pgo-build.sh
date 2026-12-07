#!/bin/sh
# Profile-guided release build of the CLI (about 20-25 % faster on a firmware run).
#
#   sh tools/pgo-build.sh <tc179x boot arguments for a representative run>
#
# e.g.  sh tools/pgo-build.sh --flash my-dump.hex --steps 60000000 --wheel 0.8,0.2@800/45
#
# You supply your own dump: the training run executes it with an instrumented build,
# the counters are merged, and the release build uses them. Output:
# target-pgo/use/release/tc179x(.exe). The profile holds only the emulator's own branch
# counts and stays in target-pgo/ (git-ignored).
set -e
[ $# -gt 0 ] || { echo "usage: sh tools/pgo-build.sh <boot args with --flash your-dump>" >&2; exit 2; }
root=$(cd "$(dirname "$0")/.." && pwd)
data="$root/target-pgo/data"
host=$(rustc -vV | sed -n 's/^host: //p')
profdata=$(rustc --print sysroot)/lib/rustlib/$host/bin/llvm-profdata
[ -x "$profdata" ] || [ -x "$profdata.exe" ] || {
  echo "llvm-profdata not found: rustup component add llvm-tools" >&2; exit 1; }
rm -rf "$data" && mkdir -p "$data"
RUSTFLAGS="-Cprofile-generate=$data" cargo build --release -p tc179x --target-dir "$root/target-pgo/gen"
"$root/target-pgo/gen/release/tc179x" boot "$@" > /dev/null
"$profdata" merge -o "$data/merged.profdata" "$data"
RUSTFLAGS="-Cprofile-use=$data/merged.profdata" cargo build --release -p tc179x --target-dir "$root/target-pgo/use"
echo "built $root/target-pgo/use/release/tc179x"
