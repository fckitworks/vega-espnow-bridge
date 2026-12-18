#!/usr/bin/env bash
# Compile and run host-side unit tests for the pure-C protocol modules.
set -euo pipefail
cd "$(dirname "$0")/.."
out="${TMPDIR:-/tmp}/vega_host_tests"
cc -std=c11 -Wall -Wextra -Werror -O1 -Iinclude \
   test/test_host.c src/vega_frame.c src/vega_protocol.c src/cp1251.c src/link_proto.c \
   -o "$out"
"$out"
