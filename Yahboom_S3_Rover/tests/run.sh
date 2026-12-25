#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
out=$(mktemp)
trap 'rm -f "$out"' EXIT
cc -std=c11 -Wall -Wextra -Werror -O2 -I main main/drive.c main/x3.c tests/core.c -lm -o "$out"
"$out" tests/x3_capture.bin
python3 -m unittest discover -s tests -p 'test_*.py' -v
