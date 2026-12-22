#!/bin/sh
# Host tests of the protocol code (no board, no toolchain): sh tests/run.sh
set -e
cd "$(dirname "$0")/.."
out="${TMPDIR:-/tmp}/test_rf_proto"
${CC:-cc} -Wall -Wextra -Werror -O2 -Isrc -o "$out" tests/test_rf_proto.c src/rf_proto.c
"$out"
