#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
out=$(mktemp)
trap 'rm -f "$out"' EXIT
for scale in 1 2; do
flags=""
if [ "$scale" = 2 ]; then flags=-DCONFIG_ROVER_X3_HALF_DEGREE=1; fi
cc $flags -std=c11 -Wall -Wextra -Werror -O2 -I main main/drive.c main/x3.c tests/core.c -lm -o "$out"
"$out" tests/x3_capture.bin
done
python3 -m unittest discover -s tests -p 'test_*.py' -v
