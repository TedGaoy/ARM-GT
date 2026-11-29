"""Distribution boundaries and integrity checks, without serial or GUI access."""
import hashlib
import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
import zipfile

ROOT = Path(__file__).resolve().parents[2]


def module(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / 'Tools/Mujoco/Distribution' / f'{name}.py')
    loaded = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(loaded)
    return loaded


builder = module('build_package')
doctor = module('doctor')


class DistributionTests(unittest.TestCase):
    def test_integrity_detects_changed_missing_and_unsafe_files(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            data = b'production file'
            (root / 'app.py').write_bytes(data)
            record = {'bytes': len(data), 'sha256': hashlib.sha256(data).hexdigest()}
            def manifest(name='app.py'):
                (root / 'manifest.json').write_text(json.dumps({'files': {name: record}}))
            manifest()
            self.assertEqual(doctor.verify_files(root), 1)
            (root / 'app.py').write_bytes(b'changed content')  # Same size: must hash.
            with self.assertRaisesRegex(ValueError, 'SHA256'):
                doctor.verify_files(root)
            (root / 'app.py').unlink()
            with self.assertRaisesRegex(ValueError, 'Missing'):
                doctor.verify_files(root)
            manifest('../outside.py')
            with self.assertRaisesRegex(ValueError, 'Unsafe'):
                doctor.verify_files(root)

    def test_redaction_preserves_angles_directions_and_relative_asset_paths(self):
        source = {'local': r'C:\Users\someone\video.mp4', 'nested': ['D:/CAD/arm'],
                  'joints': [{'target_deg': 64.05}], 'direction': [1, -1],
                  'model': 'Docs/Models/zongzhuang_2.urdf'}
        result = builder.clean_paths(source)
        self.assertEqual(result['local'], 'source-not-included/video.mp4')
        self.assertEqual(result['nested'], ['source-not-included/arm'])
        for name in ('joints', 'direction', 'model'):
            self.assertEqual(result[name], source[name])
        self.assertEqual(source['local'], r'C:\Users\someone\video.mp4')

    def test_zip_excludes_local_logs_and_bytecode_and_preserves_unicode(self):
        with tempfile.TemporaryDirectory() as directory:
            parent = Path(directory)
            stage = parent / '中文 路径'
            for name in ['README_中文.md', 'Runtime/lib.py', 'Logs/Serial/local.log',
                         'Logs/Setup/private.json', 'Runtime/__pycache__/lib.pyc']:
                path = stage / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text('test', encoding='utf-8')
            output = parent / 'package.zip'
            builder.archive(stage, output)
            with zipfile.ZipFile(output) as archive:
                self.assertEqual(set(archive.namelist()),
                                 {'ArmViewer/README_中文.md', 'ArmViewer/Runtime/lib.py'})
            with self.assertRaises(FileExistsError):
                builder.archive(stage, output)


if __name__ == '__main__':
    unittest.main()
