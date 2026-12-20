#!/bin/sh
# Build the STM8 firmware (SDCC) and the SWIM tools (libusb).
#   ./build.sh            -> motor_test + curtain + ctl + ctl2
#   ./build.sh curtain    -> only curtain
# SDCC: set SDCC_BIN=/path/to/sdcc/bin or have sdcc in PATH (tested with SDCC 4.6.0)
set -eu
cd "$(dirname "$0")"
SDCC="${SDCC_BIN:+$SDCC_BIN/}sdcc"
LIBUSB_CFLAGS=$(pkg-config --cflags libusb-1.0 2>/dev/null || echo "-I/opt/homebrew/include/libusb-1.0")
LIBUSB_LIBS=$(pkg-config --libs libusb-1.0 2>/dev/null || echo "-L/opt/homebrew/lib -lusb-1.0")
mkdir -p build
for f in ${1:-motor_test curtain}; do
  # Search more register allocations for the 8 KiB curtain image.
  alloc=""
  if [ "$f" = curtain ]; then alloc="--max-allocs-per-node 20000"; fi
  "$SDCC" -mstm8 --std-c99 --opt-code-size $alloc --stack-loc 0x03ff --code-size 8192 $f.c -o build/$f.ihx
  printf '%s: ' $f; grep -E '^CODE ' build/$f.map | awk '{print $5, "bytes code"}'
  # whole image (vectors + init data + code) must end below 0xA000 (8 KB flash);
  # SDCC --code-size only checks the CODE area
  cs=$(awk '$2=="s_CODE"{print $1; exit}' build/$f.map); cl=$(awk '$2=="l_CODE"{print $1; exit}' build/$f.map)
  end=$((0x$cs + 0x$cl))
  if [ "$end" -gt 40960 ]; then echo "  ERROR: $f image ends at $(printf 0x%X $end), over 8 KB flash"; exit 1; fi
  echo "  image end $(printf 0x%X $end), $((40960 - end)) bytes free"
done
cc -O1 -Wall -o build/ctl ctl.c $LIBUSB_CFLAGS $LIBUSB_LIBS
cc -O1 -Wall -o build/ctl2 ctl2.c $LIBUSB_CFLAGS $LIBUSB_LIBS
# host simulation (no hardware)
cc -std=c99 -w -O1 -o build/test_host test_host.c -lm
