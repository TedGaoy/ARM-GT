"""Portable distribution checks: actual application, no COM port access."""
from __future__ import annotations

import argparse
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import platform
import struct
import subprocess
import sys
import time
import traceback

ROOT = Path(__file__).resolve().parent


def verify_files(root=ROOT):
    manifest = json.loads((root / 'manifest.json').read_text(encoding='utf-8'))
    failures = []
    for name, entry in manifest['files'].items():
        path = (root / name).resolve()
        if not path.is_relative_to(root.resolve()):
            failures.append(f'Unsafe manifest path: {name}')
            continue
        if not path.is_file() or path.stat().st_size != entry['bytes']:
            failures.append(f'Missing or wrong size: {name}')
        else:
            with path.open('rb') as stream:
                if hashlib.file_digest(stream, 'sha256').hexdigest() != entry['sha256']:
                    failures.append(f'Wrong SHA256: {name}')
    if failures:
        raise ValueError('\n'.join(failures[:20]))
    return len(manifest['files'])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--verify', action='store_true')
    parser.add_argument('--render', action='store_true')
    args = parser.parse_args()
    logs = ROOT / 'Logs/Setup'
    logs.mkdir(parents=True, exist_ok=True)
    report = {'ok': False, 'serial_opened': False, 'root': str(ROOT),
              'python': sys.version, 'platform': platform.platform(), 'checks': {}}
    try:
        assert sys.platform == 'win32' and struct.calcsize('P') == 8, 'Windows x64 required'
        assert sys.version_info[:2] == (3, 11), 'Packaged Python 3.11 required'
        assert sys.prefix == str(ROOT / 'Runtime'), 'Use the packaged Runtime/python.exe'
        if args.verify:
            report['checks']['verified_files'] = verify_files()
        for line in (ROOT / 'requirements-lock.txt').read_text().splitlines():
            if line.strip():
                name, expected = line.split('==')
                actual = importlib.metadata.version(name)
                assert actual == expected, f'{name}: expected {expected}, found {actual}'
        report['checks']['dependencies'] = 'locked versions match'
        sys.path.insert(0, str(ROOT / 'Tools/Mujoco'))
        from model import ArmModel, standby_angles
        from telemetry import Decoder, read_packets
        from PySide6.QtSerialPort import QSerialPort  # Import only; never instantiate/open.
        assert QSerialPort is not None
        import numpy as np
        arm = ArmModel()
        angles = standby_angles()
        q = arm.show_native(angles)
        assert arm.model.nq == 6 and arm.model.nu == 0
        assert np.all(np.isfinite(arm.gravity(q)))
        report['checks']['model'] = {'joints': arm.model.nq, 'actuators': arm.model.nu,
                                     'urdf_sha256': arm.alignment.sha256,
                                     'standby_native_deg': angles.tolist()}
        sample = ROOT / 'Docs/DR/Calibration/gravity1_trial_2026-11-16.log'
        packets, rejected = read_packets(sample)
        usable = [p for p in packets if p.usable]
        assert usable, 'No complete poses in example log'
        arm.show_native(usable[-1].values('angle_deg'))
        fast = (b'P3 seq=50 ms=100 mode=GC_ACTIVE on=3F valid=3F set=3F age=2 '
                b'mdeg=1000,2000,3000,4000,5000,6000\n')
        assert Decoder().feed(fast)[0].values('angle_deg') == (1, 2, 3, 4, 5, 6)
        report['checks']['decoder'] = {'historical_poses': len(usable),
                                      'historical_rejected': rejected, 'P3': True}
        if args.render:
            shot = logs / 'render_check.png'
            info = shot.with_suffix('.render.json')
            # Remove only the two previous outputs so an old success cannot pass this run.
            shot.unlink(missing_ok=True)
            info.unlink(missing_ok=True)
            started = time.time()
            with (logs / 'render_stdout.log').open('w', encoding='utf-8') as out, \
                    (logs / 'render_stderr.log').open('w', encoding='utf-8') as err:
                result = subprocess.run([sys.executable, str(ROOT / 'Tools/Mujoco/app.py'),
                                         '--replay', str(sample), '--screenshot', str(shot)],
                                        cwd=ROOT, stdout=out, stderr=err, timeout=45,
                                        env={**os.environ, 'PYTHONDONTWRITEBYTECODE': '1'})
            assert result.returncode == 0, f'Viewer exited with {result.returncode}'
            assert shot.is_file() and shot.stat().st_size > 10000 and info.is_file()
            render = json.loads(info.read_text())
            assert min(render['render_pixels']) > 0 and render['msaa_samples'] > 0
            report['checks']['render'] = {**render, 'elapsed_seconds': round(time.time()-started, 2)}
        report['ok'] = True
    except Exception:
        report['error'] = traceback.format_exc()
    (logs / 'self_check.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    print(json.dumps(report, ensure_ascii=True, indent=2))
    return 0 if report['ok'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
