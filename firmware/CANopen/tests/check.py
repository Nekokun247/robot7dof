import configparser
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from monitor import frames, packet, decode
eds = configparser.ConfigParser(strict=False, interpolation=None)
eds.read(Path(__file__).with_name('ZDT-X.eds'), encoding='utf-8-sig')
for key, expected in {'1600':[0x60400010], '1601':[0x607a0020,0x60400010],
                      '1602':[0x60ff0020], '1A00':[0x60410010,0x60610008],
                      '1A01':[0x60640020,0x606c0020]}.items():
    for i, entry in enumerate(expected, 1):
        assert int(eds[f'{key}sub{i}']['DefaultValue'],0)==entry
wire=packet(0xc0,0,bytes(95))
bad=bytearray(wire)
bad[-1]^=1
buf=bytearray(b'noise'+bad+wire[:-1])
assert not list(frames(buf))
buf.extend(wire[-1:])
msg,=list(frames(buf))
assert len(decode(msg[2:]))==40
print('PASS EDS mapping, fragmented telemetry, CRC reject/resync')

from monitor import BASE, EXTRA, BASE_FIELDS, EXTRA_FIELDS, sequence_gap
assert BASE.size == 95 and EXTRA.size == 96
payload = BASE.pack(*([0]*39 + [63])) + EXTRA.pack(*range(1, 25))
assert len(payload) == 191
assert len(BASE_FIELDS) == 40 and len(EXTRA_FIELDS) == 24
wire = packet(0xc0, 1, payload)
assert len(wire) == 198
buf = bytearray()
stats = dict(crc_errors=0, discarded_bytes=0)
bad = bytearray(wire)
bad[-1] ^= 1
result = []
for byte in bytes(bad) + wire:
    buf.append(byte)
    result.extend(frames(buf, stats))
assert len(result) == 1 and stats["crc_errors"] >= 1
row = decode(result[0][2:])
assert row[39] == 63 and tuple(row[40:]) == tuple(range(1, 25))
assert sequence_gap(None, (1, 10)) == (0, 0)
assert sequence_gap((1, 10), (4, 40)) == (2, 0)
assert sequence_gap((0xffffffff, 0xffffffff), (0, 9)) == (0, 0)
assert sequence_gap((1000, 10000), (1, 10)) == (0, 1)
print("PASS v0.1.1 telemetry layout, CRC, sequence gaps and wraparound")

from monitor import MOTION,MOTION_FIELDS,following_error
base=list(BASE.unpack(payload[:BASE.size]));base[4]=2;base[14]=-20
motion=MOTION.pack(-30,148,3,18,2,0,0)
v3=BASE.pack(*base)+payload[BASE.size:]+motion
assert len(v3)==207 and len(packet(0xc0,1,v3))==214
row=decode(v3)
assert len(row)==len(BASE_FIELDS)+len(EXTRA_FIELDS)+len(MOTION_FIELDS)
assert following_error(row[:len(BASE_FIELDS)],row[-len(MOTION_FIELDS):])==-10
assert following_error(base,(0,0,0,0,0,0,0))==""
assert next(frames(bytearray(packet(0xc0,1,v3))))[2:]==v3
print("PASS V3 207-byte framing and signed paired target/actual error")
