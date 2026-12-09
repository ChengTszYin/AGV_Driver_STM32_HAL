#!/usr/bin/env bash
# Live RS-485 (USART2) receive-path probe for the DDSM115 wheels.
#
# Reads the firmware's own [MOT] counters plus the USART/DMA/GPIO registers
# straight out of the running target over SWD - no USB-TTL on PB10 required.
# The CPU keeps running (hot-plug), so the numbers are the live values.
#
# Usage: ./tools/swd_motrx_diag.sh [path/to/robot_r2_agv.elf]
# Needs: ST-LINK connected, target powered, arm-none-eabi-nm + python3.
set -uo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ELF="${1:-$ROOT/Debug/robot_r2_agv.elf}"

CUBEIDE_ROOT="${CUBEIDE_ROOT:-/home/dllm/st/stm32cubeide_1.18.0}"
BINPATH="$(ls -d "$CUBEIDE_ROOT"/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.*/tools/bin 2>/dev/null | head -1)"
CLI="${STM32_PROGRAMMER_CLI:-$(ls -d "$CUBEIDE_ROOT"/plugins/com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.linux64_*/tools/bin/STM32_Programmer_CLI 2>/dev/null | head -1)}"
export PATH="$PATH:$BINPATH"

die() { echo "ERROR: $*" >&2; exit 1; }

[ -f "$ELF" ] || die "ELF not found: $ELF (build with: cd Debug && make all -j8)"
[ -x "$CLI" ] || die "STM32_Programmer_CLI not found (set STM32_PROGRAMMER_CLI)"
command -v arm-none-eabi-nm >/dev/null || die "arm-none-eabi-nm not in PATH"
command -v python3 >/dev/null || die "python3 not in PATH"

sym() { arm-none-eabi-nm "$ELF" | awk -v n="$1" '$3 == n { print "0x"$1; exit }'; }

ADR_CNT="$(sym motRxBytes)";  [ -n "$ADR_CNT" ]  || die "symbol motRxBytes missing (old firmware?)"
ADR_BUF="$(sym motorRxBuf)";  [ -n "$ADR_BUF" ]  || die "symbol motorRxBuf missing"
ADR_UART="$(sym huart2)";     [ -n "$ADR_UART" ] || die "symbol huart2 missing"

TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

read_mem() { # <addr> <size> <outfile>
  timeout 120 "$CLI" -c port=SWD mode=hotplug -r "$1" "$2" "$3" >/dev/null 2>&1 \
    || die "SWD read failed at $1 (ST-LINK busy? target unpowered?)"
}

echo "== sampling motor RX counters (2 snapshots, 3 s apart) =="
read_mem "$ADR_CNT" 0x24 "$TMP/cnt_a.bin"
sleep 3
read_mem "$ADR_CNT" 0x24 "$TMP/cnt_b.bin"
# DMA1 Stream 5 = USART2_RX: CR, NDTR, PAR, M0AR, M1AR, FCR
read_mem 0x40026088 0x18 "$TMP/s5.bin"
read_mem 0x40004400 0x04 "$TMP/sr.bin"      # USART2 SR
read_mem 0x4000440C 0x04 "$TMP/cr1.bin"     # USART2 CR1
read_mem 0x40004414 0x04 "$TMP/cr3.bin"     # USART2 CR3
read_mem 0x40020000 0x04 "$TMP/moder.bin"   # GPIOA MODER
read_mem 0x4002000C 0x04 "$TMP/pupdr.bin"   # GPIOA PUPDR
read_mem 0x40020020 0x04 "$TMP/afrl.bin"    # GPIOA AFRL (PA0..PA7)
read_mem "$ADR_UART" 0x50 "$TMP/uart.bin"   # huart2 handle


python3 - "$TMP" "$ADR_CNT" "$ADR_BUF" "$ADR_UART" <<'PY'
import struct
import sys

tmp, adr_cnt, adr_buf, adr_uart = sys.argv[1:5]


def blob(name):
    with open('%s/%s' % (tmp, name), 'rb') as fh:
        return fh.read()


def u32(buf, off):
    return struct.unpack_from('<I', buf, off)[0]


def u16(buf, off):
    return struct.unpack_from('<H', buf, off)[0]


a, b = blob('cnt_a.bin'), blob('cnt_b.bin')
# layout in Core/Src/freertos.cpp: motorRxRead, motRxBytes, motRxFrames,
# motRxRejects, motRxRearms, motRxIdMask, motRxLast[10]
by_a, fr_a, rj_a = u32(a, 4), u32(a, 8), u32(a, 12)
by_b, fr_b, rj_b, rr_b = u32(b, 4), u32(b, 8), u32(b, 12), u32(b, 16)
mask, last = u32(b, 20), b[24:34]

rxps = (by_b - by_a) / 3.0
frps = (fr_b - fr_a) / 3.0

print()
print('firmware counters (motRxBytes @ %s)' % adr_cnt)
print('  bytes    total=%-8d %+d in 3 s  (%.0f B/s, expect ~880)' % (by_b, by_b - by_a, rxps))
print('  frames   total=%-8d %+d in 3 s  (%.0f frm/s, expect ~88)' % (fr_b, fr_b - fr_a, frps))
print('  rejects  total=%-8d %+d          rearms=%d' % (rj_b, rj_b - rj_a, rr_b))
print('  id mask  0x%X (bit0=M1 bit1=M2 bit2=M3 bit3=M4)  last= %s' % (mask, last.hex(' ')))

s5 = blob('s5.bin')
cr, ndtr, par, m0ar = u32(s5, 0), u32(s5, 4), u32(s5, 8), u32(s5, 12)
sizes = ('byte', 'half', 'word')
print()
print('DMA1_Stream5 (USART2_RX)')
print('  CR   = 0x%08X EN=%d CIRC=%d MINC=%d PINC=%d DIR=%s PSIZE=%s MSIZE=%s'
      % (cr, cr & 1, (cr >> 8) & 1, (cr >> 10) & 1, (cr >> 9) & 1,
         'M->P' if (cr >> 5) & 1 else 'P->M',
         sizes[(cr >> 11) & 3], sizes[(cr >> 13) & 3]))
print('  NDTR = %-5d (512 = untouched, no byte ever received)' % ndtr)
print('  PAR  = 0x%08X (USART2->DR = 0x40004404)' % par)
print('  M0AR = 0x%08X (motorRxBuf = %s)' % (m0ar, adr_buf))

sr, cr1, cr3 = u32(blob('sr.bin'), 0), u32(blob('cr1.bin'), 0), u32(blob('cr3.bin'), 0)
print()
print('USART2')
print('  SR   = 0x%08X RXNE=%d ORE=%d FE=%d NE=%d IDLE=%d'
      % (sr, (sr >> 5) & 1, (sr >> 3) & 1, sr & 1, (sr >> 2) & 1, (sr >> 4) & 1))
print('  CR1  = 0x%08X UE=%d RE=%d TE=%d RXNEIE=%d'
      % (cr1, (cr1 >> 13) & 1, (cr1 >> 2) & 1, (cr1 >> 3) & 1, (cr1 >> 5) & 1))
print('  CR3  = 0x%08X DMAR=%d EIE=%d' % (cr3, (cr3 >> 6) & 1, cr3 & 1))

moder, pupdr, afrl = u32(blob('moder.bin'), 0), u32(blob('pupdr.bin'), 0), u32(blob('afrl.bin'), 0)
modes, pulls = ('INPUT', 'OUTPUT', 'AF', 'ANALOG'), ('none', 'pull-up', 'pull-down', '?')
print()
print('GPIOA (PA2=TX / PA3=RX, expect mode=AF AF7)')
ok_pins = True
for pin in (2, 3):
    mode = modes[(moder >> (2 * pin)) & 3]
    af = (afrl >> (4 * pin)) & 0xF
    pull = pulls[(pupdr >> (2 * pin)) & 3]
    ok_pins = ok_pins and mode == 'AF' and af == 7
    print('  PA%d mode=%-6s AF%-2d pull=%s' % (pin, mode, af, pull))

u = blob('uart.bin')
# 72-byte handle (-fshort-enums): hdmatx@56 hdmarx@60 Lock@64 gState@65
# RxState@66 ErrorCode@68
states = {0x00: 'RESET', 0x20: 'READY', 0x21: 'BUSY_TX', 0x22: 'BUSY_RX',
          0x23: 'BUSY_TX_RX', 0x24: 'TIMEOUT', 0xE0: 'ERROR'}
print()
print('huart2 @ %s' % adr_uart)
print('  Instance=%08X baud=%d mode=0x%02X pRxBuffPtr=%08X RxXferSize=%d RxXferCount=%d'
      % (u32(u, 0), u32(u, 4), u32(u, 20), u32(u, 40), u16(u, 44), u16(u, 46)))
print('  hdmatx=%08X hdmarx=%08X' % (u32(u, 56), u32(u, 60)))
print('  gState=0x%02X %-9s RxState=0x%02X %-9s ErrorCode=0x%08X'
      % (u[65], states.get(u[65], '?'), u[66], states.get(u[66], '?'), u32(u, 68)))

print()
print('== VERDICT ==')
if frps >= 5 and mask:
    print('  OK: drives are answering (%.0f frm/s, ids=0x%X).' % (frps, mask))
elif rxps == 0:
    print('  DEAD LINE: not one byte reached PA3. MCU/USART/DMA config is fine,')
    print('  so the break is in the transceiver or on the bus:')
    print('    - module RO not wired to PA3 (check continuity)')
    print('    - receiver disabled (/RE tied high, or DE and /RE tied to 3.3 V')
    print('      so the driver is always on and the receiver never is)')
    print('    - A/B swapped, no common ground, or a send-only module')
elif frps == 0 and not mask:
    print('  BYTES BUT NO FRAMES: PA3 is alive but nothing parses.')
    if last and last[0] in (1, 2, 3, 4, 5):
        print('    first byte 0x%02X looks like our own TX echo -> drives silent' % last[0])
    print('    rejects=%d climbing means framing/CRC mismatch: check baud rate,' % rj_b)
    print('    RS-485 turn-around clipping, or duplicate drive IDs.')
else:
    print('  PARTIAL: %.0f frm/s, ids=0x%X, rejects=%d - only some drives answer.'
          % (frps, mask, rj_b))
if not ok_pins:
    print('  WARNING: PA2/PA3 are not AF7 any more - something re-muxed them.')
PY
