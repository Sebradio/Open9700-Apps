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
    -Wall -Wextra -Wno-unused-parameter -Wno-sign-compare -Wno-type-limits \
    -I$SDK -I$ROOT/src/common -I$ROOT/src/dmr -I$ROOT/src/modes"
LF="-nostdlib -T $SDK/app.ld -Wl,--gc-sections -Wl,--emit-relocs -Wl,--no-dynamic-linker"

compile_obj() {
    arm-none-eabi-gcc $CF -c "$1" -o "$2"
}

echo "=== Common objects ==="
compile_obj "$SDK/icap_start.S"                "$BLD/icap_start.o"
compile_obj "$ROOT/src/common/mini_libc.c"     "$BLD/mini_libc.o"
compile_obj "$ROOT/src/common/ic9700_isr_tap.S" "$BLD/ic9700_isr_tap.o"
for s in fsk4.c crc.c txmod.c dsp_math.c ambe_dec.c ambe_frame.c ambe_parms.c ambe_tables.c ambe_dstar_tables.c vmath.c; do
    compile_obj "$ROOT/src/dmr/$s" "$BLD/${s%.c}.o"
done

COMMON_BASE="$BLD/icap_start.o $BLD/mini_libc.o"
COMMON_ISR="$BLD/icap_start.o $BLD/mini_libc.o $BLD/ic9700_isr_tap.o"
FSK_OBJS="$BLD/fsk4.o $BLD/crc.o $BLD/txmod.o $BLD/dsp_math.o"
AMBE_OBJS="$BLD/ambe_dec.o $BLD/ambe_frame.o $BLD/ambe_parms.o $BLD/ambe_tables.o $BLD/ambe_dstar_tables.o $BLD/vmath.o"

echo "=== 1. DVTEST.APP ==="
compile_obj "$ROOT/src/dvtest/dvtest.c" "$BLD/dvtest.o"
arm-none-eabi-gcc $CF $LF $COMMON_BASE "$BLD/dvtest.o" -lgcc -o "$BLD/dvtest.elf"
python3 "$SDK/mkapp.py" "$BLD/dvtest.elf" "$OUT/DVTEST.APP" --name DVTEST --models 2 --stack 4096 --abi 3

echo "=== 2. DMR.APP ==="
for s in dmr_app.c dmr_demod.c dmr_l2.c; do compile_obj "$ROOT/src/dmr/$s" "$BLD/${s%.c}.o"; done
arm-none-eabi-gcc $CF $LF $COMMON_ISR $FSK_OBJS $AMBE_OBJS "$BLD/dmr_app.o" "$BLD/dmr_demod.o" "$BLD/dmr_l2.o" -lgcc -o "$BLD/dmr.elf"
python3 "$SDK/mkapp.py" "$BLD/dmr.elf" "$OUT/DMR.APP" --name DMR --models 2 --stack 6144 --abi 3 --background --mode DMR:keep

echo "=== 3. NXDN.APP ==="
for s in nxdn_app.c nxdn_core.c; do compile_obj "$ROOT/src/modes/$s" "$BLD/${s%.c}.o"; done
arm-none-eabi-gcc $CF $LF $COMMON_ISR $FSK_OBJS $AMBE_OBJS "$BLD/nxdn_app.o" "$BLD/nxdn_core.o" -lgcc -o "$BLD/nxdn.elf"
python3 "$SDK/mkapp.py" "$BLD/nxdn.elf" "$OUT/NXDN.APP" --name NXDN --models 2 --stack 6144 --abi 3 --background --mode NXDN:keep

echo "=== 4. YSF.APP (C4FM) ==="
for s in ysf_app.c ysf_core.c p25_demod.c p25_fec.c imbe_frame.c; do compile_obj "$ROOT/src/modes/$s" "$BLD/${s%.c}.o"; done
arm-none-eabi-gcc $CF $LF $COMMON_ISR $FSK_OBJS $AMBE_OBJS "$BLD/ysf_app.o" "$BLD/ysf_core.o" "$BLD/p25_demod.o" "$BLD/p25_fec.o" "$BLD/imbe_frame.o" -lgcc -o "$BLD/ysf.elf"
python3 "$SDK/mkapp.py" "$BLD/ysf.elf" "$OUT/YSF.APP" --name C4FM --models 2 --stack 6144 --abi 3 --background --mode C4FM:keep

echo "=== 5. P25.APP ==="
for s in p25_app.c p25_frame.c p25_tsbk.c imbe_dec.c imbe_parms.c imbe_tables.c; do
    compile_obj "$ROOT/src/modes/$s" "$BLD/${s%.c}.o"
done
arm-none-eabi-gcc $CF $LF $COMMON_ISR $FSK_OBJS "$BLD/vmath.o" "$BLD/p25_demod.o" \
    "$BLD/p25_app.o" "$BLD/p25_frame.o" "$BLD/p25_fec.o" "$BLD/p25_tsbk.o" \
    "$BLD/imbe_dec.o" "$BLD/imbe_frame.o" "$BLD/imbe_parms.o" "$BLD/imbe_tables.o" \
    -lgcc -o "$BLD/p25.elf"
python3 "$SDK/mkapp.py" "$BLD/p25.elf" "$OUT/P25.APP" --name P25 --models 2 --stack 6144 --abi 3 --background --mode P25:keep

echo "=== Size check (must be < 86016 B including stack!) ==="
arm-none-eabi-size "$BLD/dvtest.elf" "$BLD/dmr.elf" "$BLD/nxdn.elf" "$BLD/ysf.elf" "$BLD/p25.elf"
ls -lh "$OUT/"*.APP
