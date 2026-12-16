#!/usr/bin/env python3
"""Build ISP.mediacapture + sanitized V57 CMCapture plists and append them into an NGPUADD2 gpuaddon.bin."""
import argparse
import struct
import subprocess
import sys
import tempfile
import zlib
from pathlib import Path


def append_tree(buf: bytearray, root: Path, prefix: str) -> int:
    added = 0
    for fp in sorted(root.rglob('*')):
        if not fp.is_file():
            continue
        rel = prefix + '/' + fp.relative_to(root).as_posix()
        raw = fp.read_bytes()
        packed = zlib.compress(raw, 6)
        mode = 0o755 if fp.name == 'ISP.mediacapture' else 0o644
        name_b = rel.encode('utf-8') + b'\x00'
        rec = bytearray()
        rec.extend(struct.pack('<IIQQ', len(name_b), mode, len(raw), len(packed)))
        rec.extend(name_b)
        rec.extend(b'\x00' * ((-len(name_b)) & 7))
        rec.extend(packed)
        rec.extend(b'\x00' * ((-len(packed)) & 7))
        buf.extend(rec)
        added += 1
    return added


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('addon', type=Path, help='Existing NGPUADD2 gpuaddon.bin to append into (modified in place)')
    p.add_argument('--os-camera-v57', type=Path, default=None, help='Original CMCapture.framework/V57 plists dir')
    p.add_argument('--target', choices=('ios27', 'ios', 'macos27'), default='ios27')
    args = p.parse_args()

    scripts = Path(__file__).resolve().parent
    addon = args.addon.expanduser().resolve()
    cur = bytearray(addon.read_bytes())
    if cur[:8] != b'NGPUADD2':
        raise SystemExit(f'{addon} is not an NGPUADD2 image')
    cur_count, cur_res, cur_total = struct.unpack_from('<IIQ', cur, 8)
    if cur_total != len(cur):
        raise SystemExit(f'NGPUADD2 length mismatch: {cur_total} != {len(cur)}')

    with tempfile.TemporaryDirectory(prefix='fuxi-camera-addon-') as td:
        tmp = Path(td)
        cam_out = tmp / 'camera'
        subprocess.run([sys.executable, str(scripts / 'build-camera-hal.py'), str(cam_out), args.target], check=True)
        added = append_tree(cur, cam_out / 'MediaCapture', 'camera/MediaCapture')
        if args.os_camera_v57:
            v57_out = tmp / 'camera-v57'
            subprocess.run([sys.executable, str(scripts / 'sanitize-camera-v57.py'),
                            '--source', str(args.os_camera_v57.expanduser().resolve()), '--output', str(v57_out)], check=True)
            added += append_tree(cur, v57_out, 'camera-v57')

    struct.pack_into('<IIQ', cur, 8, cur_count + added, cur_res, len(cur))
    addon.write_bytes(cur)
    print(f'PASS: appended {added} camera files into {addon} ({len(cur)} bytes)')


if __name__ == '__main__':
    main()
