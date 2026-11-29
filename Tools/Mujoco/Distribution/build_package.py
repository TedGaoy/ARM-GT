"""Build a relocatable Windows x64 bundle from the tested viewer environment.

Run with the project's existing MuJoCo Python, not a system interpreter.
No firmware or serial I/O. Existing output directories are never removed.
"""
from __future__ import annotations

import argparse
import hashlib
import importlib.metadata as metadata
import json
from pathlib import Path
import re
import shutil
import sys
import zipfile

SOURCE = Path(__file__).resolve().parents[3]
TEMPLATES = Path(__file__).resolve().parent


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def clean_paths(value):
    if isinstance(value, dict):
        return {key: clean_paths(item) for key, item in value.items()}
    if isinstance(value, list):
        return [clean_paths(item) for item in value]
    if isinstance(value, str) and re.match(r'^[A-Za-z]:[/\\]', value):
        return 'source-not-included/' + value.replace('\\', '/').rsplit('/', 1)[-1]
    return value


def build(stage, runtime_zip):
    if stage.exists():
        raise FileExistsError(f'Refusing to overwrite staging directory: {stage}')
    stage.mkdir(parents=True)
    runtime = stage / 'Runtime'
    runtime.mkdir()
    with zipfile.ZipFile(runtime_zip) as archive:
        for name in archive.namelist():
            if not (runtime / name).resolve().is_relative_to(runtime.resolve()):
                raise ValueError(f'Unsafe Python ZIP member: {name}')
        archive.extractall(runtime)
    if not (runtime / 'python311.dll').is_file():
        raise ValueError('Expected official Python 3.11 Windows embeddable archive')
    (runtime / 'python311._pth').write_text(
        'python311.zip\n.\nLib/site-packages\n../Tools/Mujoco\nimport site\n', encoding='ascii')
    packages = runtime / 'Lib/site-packages'
    versions = []
    locks = (TEMPLATES / 'requirements-lock.txt').read_text().splitlines()
    names = [line.split('==')[0] for line in locks if line.strip()] + ['pip', 'setuptools']
    for line in locks:
        if line.strip():
            name, expected = line.split('==')
            if metadata.version(name) != expected:
                raise ValueError(f'Build environment does not match lock: {line}')
    for name in names:
        dist = metadata.distribution(name)
        base = Path(dist.locate_file('')).resolve()
        copied = []
        for relative in dist.files or []:
            source = Path(dist.locate_file(relative)).resolve()
            if not source.is_relative_to(base) or not source.is_file():
                continue  # Installed Scripts entry points are not used.
            if source.suffix == '.pyc' or '__pycache__' in source.parts:
                continue
            relative = source.relative_to(base)
            dest = packages / relative
            dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, dest)
            copied.append(relative.as_posix())
        versions.append({'name': dist.metadata['Name'], 'version': dist.version,
                         'license_files': [p for p in copied if any(
                             word in p.lower() for word in ('license', 'copying', 'notice'))]})
    # MuJoCo imports before Qt; make the Qt-distributed VC runtime available
    # in the executable directory without relying on installed system VC tools.
    for source in (packages / 'PySide6').glob('*140*.dll'):
        shutil.copy2(source, runtime / source.name)
    paths = ['Tools/Mujoco/app.py', 'Tools/Mujoco/model.py', 'Tools/Mujoco/receiver.py',
             'Tools/Mujoco/telemetry.py', 'Docs/Models/zongzhuang_2.urdf',
             'Docs/DR/Calibration/reference_pose_2026-11-15.json',
             'Docs/DR/Calibration/gravity1_trial_2026-11-16.log',
             'Config/Arm/DrEmpower/standby_pose.json', 'Tools/Mujoco/assets/source.json']
    paths += [p.relative_to(SOURCE).as_posix()
              for p in (SOURCE / 'Tools/Mujoco/assets/meshes').glob('*.STL')]
    source_hashes = {}
    for name in paths:
        source = SOURCE / name
        dest = stage / name
        dest.parent.mkdir(parents=True, exist_ok=True)
        if source.suffix == '.json':
            dest.write_text(json.dumps(clean_paths(json.loads(source.read_text(encoding='utf-8-sig'))),
                                       ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        else:
            shutil.copy2(source, dest)
        source_hashes[name] = {'source_sha256': digest(source), 'packaged_sha256': digest(dest)}
    for name in ['START.cmd', 'INSTALL.cmd', 'launch.ps1', 'install.ps1', 'doctor.py',
                 'requirements-lock.txt', 'AGENT_SETUP.md', 'README_中文.md', 'THIRD_PARTY_NOTICES.md']:
        source = TEMPLATES / name
        # Windows PowerShell 5.1 needs a BOM for Chinese content if added later.
        if source.suffix in ('.ps1', '.cmd'):
            encoding = 'utf-8-sig' if source.suffix == '.ps1' else 'ascii'
            (stage / name).write_bytes(source.read_text(encoding='utf-8').replace('\r\n', '\n')
                                      .replace('\n', '\r\n').encode(encoding))
        else:
            shutil.copy2(source, stage / name)
    release = {'name': 'ArmViewer Windows x64', 'date': '2026-11-19',
               'python_runtime': '3.11.9 x64 embeddable',
               'python_runtime_url': 'https://www.python.org/ftp/python/3.11.9/python-3.11.9-embed-amd64.zip',
               'python_archive_sha256': digest(runtime_zip), 'packages': versions,
               'source_files': source_hashes, 'serial_io': 'read-only; disconnected on launch',
               'firmware_included': False, 'sample_log': 'historical 2026-11-16, not live',
               'metadata_redaction': 'Original local absolute paths replaced with source-not-included/basename.'}
    (stage / 'RELEASE_INFO.json').write_text(json.dumps(release, ensure_ascii=False, indent=2), encoding='utf-8')
    write_manifest(stage)


def write_manifest(stage):
    files = {}
    for path in sorted(stage.rglob('*')):
        relative = path.relative_to(stage)
        if (path.is_file() and relative.parts[0] != 'Logs' and path.name != 'manifest.json'
                and '__pycache__' not in relative.parts and path.suffix != '.pyc'):
            files[relative.as_posix()] = {'bytes': path.stat().st_size, 'sha256': digest(path)}
    (stage / 'manifest.json').write_text(json.dumps({'algorithm': 'SHA256', 'files': files}, indent=2), encoding='utf-8')
    print(json.dumps({'stage': str(stage), 'files': len(files),
                      'unpacked_MB': round(sum(f['bytes'] for f in files.values()) / 1024**2, 1)}))


def archive(stage, output):
    if output.exists():
        raise FileExistsError(f'Refusing to overwrite archive: {output}')
    output.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(output, 'w', compression=zipfile.ZIP_DEFLATED, compresslevel=6) as package:
        for path in sorted(stage.rglob('*')):
            if not path.is_file() or '__pycache__' in path.parts or path.suffix == '.pyc':
                continue
            relative = path.relative_to(stage)
            if relative.parts[0] == 'Logs':
                continue  # Never forward local logs or self-check screenshots.
            package.write(path, Path('ArmViewer') / relative)
    print(json.dumps({'zip': str(output), 'bytes': output.stat().st_size, 'sha256': digest(output)}))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage', required=True, type=Path)
    parser.add_argument('--runtime-zip', type=Path)
    parser.add_argument('--archive', type=Path)
    parser.add_argument('--manifest', action='store_true', help='Refresh integrity data after approved staging edits')
    args = parser.parse_args()
    if args.runtime_zip:
        build(args.stage.resolve(), args.runtime_zip.resolve())
    if args.manifest:
        write_manifest(args.stage.resolve())
    if args.archive:
        archive(args.stage.resolve(), args.archive.resolve())
    return 0


if __name__ == '__main__':
    sys.exit(main())
