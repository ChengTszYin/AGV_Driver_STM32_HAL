#!/usr/bin/env python3
"""Trigger the firmware's RS-485 bus discovery scan (Motor_Bus_Scan()).

The host command frame carries one ID byte per wheel, but the firmware maps
speeds by slot and never uses those IDs (a DDSM115 keeps its ID in flash).
So four 0xEE ID bytes are a free magic word: HostMessageParse() turns them
into scanRequest = 1 and Serial_Task runs the scan.

What the firmware then does on the 485 pair:
  1. ~1 s of continuous 0x00 carrier  -> measure A/B with a DMM now: a steady
     differential means our driver reaches the pair, ~0 V means it does not.
  2. broadcast ({0xAA,0x64,...}) and vendor read-id ({0xC8,0x64,...}) frames.
  3. stop frames (speed 0, so the wheels cannot move) to ID 1..254.

Results land in scanBytes / scanFrames / scanIds[] (readable over SWD with
./tools/swd_motrx_diag.sh) and are printed as [SCAN] lines on USART3/PB10.

usage: bus_scan.py [port]
"""
import os
import sys
import termios
import time
import tty

PORT = sys.argv[1] if len(sys.argv) > 1 else os.environ.get('AGV_PORT', '/dev/ttyUSB0')
BAUD = termios.B115200

frame = bytearray(14)
frame[0] = 0x00
for i in range(4):
    frame[1 + 3 * i] = 0xEE          # magic: asks for a bus scan
    frame[2 + 3 * i] = 0x00          # speed 0 - nothing can move
    frame[3 + 3 * i] = 0x00
frame[13] = sum(frame[:13]) & 0xFF

fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY)
try:
    tty.setraw(fd)
    attr = termios.tcgetattr(fd)
    attr[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attr[4] = attr[5] = BAUD
    termios.tcsetattr(fd, termios.TCSANOW, attr)
    os.write(fd, bytes(frame))
finally:
    os.close(fd)

print('sent %s to %s' % (frame.hex(' '), PORT))
print('scan takes ~4 s (1 s carrier + 254 ID sweep); read [SCAN] on USART3/PB10 '
      'or run ./tools/swd_motrx_diag.sh afterwards')
