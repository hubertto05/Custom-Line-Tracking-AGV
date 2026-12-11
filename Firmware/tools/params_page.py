"""Offline validation of an AGV parameter-page backup. Does not access hardware."""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import zlib

def inspect(path):
    data = Path(path).read_bytes()
    if len(data) != 1024:
        raise ValueError('Parameter backup must contain exactly 1024 bytes')
    magic, version, size = struct.unpack_from('<IHH', data)
    valid = magic == 0x4B313731 and version == 9 and size == 228
    if valid:
        stored = struct.unpack_from('<I', data, size-4)[0]
        valid = stored == (zlib.crc32(data[:size-4]) & 0xffffffff)
    return dict(file=str(path), bytes=len(data), version=version, record_bytes=size,
                valid=valid, sha256=hashlib.sha256(data).hexdigest())

if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('file')
    ap.add_argument('--require-valid', action='store_true')
    args = ap.parse_args()
    result = inspect(args.file)
    print(json.dumps(result, indent=2))
    if args.require_valid and not result['valid']:
        raise SystemExit('Backup record has invalid magic/version/size/CRC; do not restore it')
