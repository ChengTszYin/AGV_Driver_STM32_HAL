#!/usr/bin/env python3
"""Send one 14-byte host command frame to the AGV firmware over USART1.

Frame: 0x00 | id0 | spd0H spd0L | id1 | spd1H spd1L | ... | id3 | spd3H spd3L | sum(b0..b12)

usage: send_cmd.py [spd0 spd1 spd2 spd3]
"""
import os
import sys

PORT = os.environ.get('AGV_PORT', '/dev/ttyUSB0')
speeds = [int(x) for x in sys.argv[1:5]] or [0, 0, 0, 0]

frame = bytearray(14)
frame[0] = 0x00
for i, spd in enumerate(speeds[:4]):
    frame[1 + 3 * i] = i + 1
    frame[2 + 3 * i] = (spd >> 8) & 0xFF
    frame[3 + 3 * i] = spd & 0xFF
frame[13] = sum(frame[:13]) & 0xFF

fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
try:
    os.write(fd, bytes(frame))
finally:
    os.close(fd)
print('sent %s to %s' % (frame.hex(' '), PORT))
