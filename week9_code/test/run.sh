#!/bin/sh
# Chạy toàn bộ kiểm thử trên PC (cần gcc). Lần 1: ngưỡng tuần 9. Lần 2: ngưỡng tuần 12.
cd "$(dirname "$0")/.." || exit 1
SRC="test/run_tests.c common/src/*.c handset/*.c sim/*.c"
INC="-Icommon/include -Ihandset -Isim"
OUT="${TMPDIR:-/tmp}/uav_tests"
gcc -std=c11 -O2 -Wall -Wextra $INC $SRC -lm -o "$OUT" && "$OUT" "$1" || exit 1
echo; echo "######## Lặp lại với ngưỡng failsafe tuần 12 ########"
gcc -std=c11 -O2 -Wall -Wextra -DFC_FAILSAFE_W12 $INC $SRC -lm -o "$OUT" && "$OUT"
