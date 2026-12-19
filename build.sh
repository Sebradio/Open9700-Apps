#!/bin/sh
set -e
ROOT=$(cd "$(dirname "$0")" && pwd)
SDK="$ROOT/sdk"
OUT="$ROOT/docs/apps"
BLD="$ROOT/build"
mkdir -p "$OUT" "$BLD"

CF="-mcpu=cortex-a9 -marm -mfpu=neon-vfpv3 -mfloat-abi=hard -O2 -ffreestanding -nostdlib -fno-builtin \
    -ffunction-sections -fdata-sections \
    -fno-pic -mword-relocations -fno-common -fno-tree-loop-distribute-patterns -fno-section-anchors \
    -Wall -Wextra -Wno-unused-parameter -I$SDK -I$ROOT/src/common -I$ROOT/src/dmr"
LF="-nostdlib -T $SDK/app.ld -Wl,--gc-sections -Wl,--emit-relocs -Wl,--no-dynamic-linker"

echo "=== Building common objects ==="
arm-none-eabi-gcc $CF -c "$SDK/icap_start.S" -o "$BLD/icap_start.o"
arm-none-eabi-gcc $CF -c "$ROOT/src/common/mini_libc.c" -o "$BLD/mini_libc.o"

echo "=== Building DVTEST.APP ==="
arm-none-eabi-gcc $CF -c "$ROOT/src/dvtest/dvtest.c" -o "$BLD/dvtest.o"
arm-none-eabi-gcc $CF $LF "$BLD/icap_start.o" "$BLD/mini_libc.o" "$BLD/dvtest.o" -lgcc -o "$BLD/dvtest.elf"
python3 "$SDK/mkapp.py" "$BLD/dvtest.elf" "$OUT/DVTEST.APP" --name DVTEST --models 2 --stack 4096 --abi 3

echo "=== Building DMR.APP ==="
DMR_SRCS="dmr_app.c dmr_demod.c dmr_l2.c fsk4.c crc.c txmod.c dsp_math.c ambe_dec.c ambe_frame.c ambe_parms.c ambe_tables.c ambe_dstar_tables.c vmath.c"
DMR_OBJS=""
for s in $DMR_SRCS; do
    obj="$BLD/${s%.c}.o"
    arm-none-eabi-gcc $CF -Wno-sign-compare -Wno-type-limits -c "$ROOT/src/dmr/$s" -o "$obj"
    DMR_OBJS="$DMR_OBJS $obj"
done
arm-none-eabi-gcc $CF $LF "$BLD/icap_start.o" "$BLD/mini_libc.o" $DMR_OBJS -lgcc -o "$BLD/dmr.elf"
python3 "$SDK/mkapp.py" "$BLD/dmr.elf" "$OUT/DMR.APP" --name DMR --models 2 --stack 8192 --abi 3 --background --mode DMR:keep

ls -lh "$OUT/DVTEST.APP" "$OUT/DMR.APP"
arm-none-eabi-size "$BLD/dvtest.elf" "$BLD/dmr.elf"
