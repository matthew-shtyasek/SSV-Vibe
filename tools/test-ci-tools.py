"""Small checks for CI selection, process failure handling and object cache."""
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
import zipfile
from unittest import mock


def load(name):
    spec = importlib.util.spec_from_file_location(name, Path(__file__).with_name(name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


scope = load('ci-scope')
workers = load('run-test-workers')
keys = load('test-build-key')
artifacts = load('ci-artifact')
data = load('check-data')
distribution = load('check-distribution')


class Tools(unittest.TestCase):
    def test_required_distribution_content(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            source = root / 'source'
            stage = root / 'stage'
            paths = ['Doc/SSV/guide.pdf', 'Doc/SSV/Checklists/mission.xls']
            (source / 'tools').mkdir(parents=True)
            (source / 'tools/distribution-content.json').write_text(json.dumps({
                'documentation': paths[:1], 'checklist_resources': paths[1:]}))
            for path in paths:
                for base in (source, stage):
                    file = base / path
                    file.parent.mkdir(parents=True, exist_ok=True)
                    file.write_bytes(path.encode())
            self.assertEqual(distribution.verify(stage, source), 2)
            extra = source / 'Doc/SSV/unlisted.pdf'
            extra.write_bytes(b'not approved for distribution')
            with self.assertRaises(ValueError):
                distribution.verify(stage, source)
            extra.unlink()
            archive = root / 'package.zip'
            with zipfile.ZipFile(archive, 'w') as package:
                for path in paths:
                    package.write(stage / path, path)
            self.assertEqual(distribution.verify(archive, source), 2)
            (stage / paths[1]).unlink()
            with self.assertRaises(ValueError):
                distribution.verify(stage, source)
            with zipfile.ZipFile(archive, 'w') as package:
                package.write(stage / paths[0], paths[0])
            with self.assertRaises(ValueError):
                distribution.verify(archive, source)

    def test_mesh_inputs_without_generated_headers(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            project = root / 'meshres.vcxproj'
            project.write_text('<Project xmlns="http://schemas.microsoft.com/developer/msbuild/2003">'
                               '<ItemGroup><CustomBuild Include="panel.msh" /></ItemGroup></Project>')
            mesh = root / 'panel.msh'
            invalid = '0 0 0 0-1 0 0.5 0.5'
            mesh.write_text('MSHX1\nGROUPS 1\nLABEL panel\nGEOM 4 0\n' + (invalid + '\n') * 4)
            with mock.patch.object(data, 'errors', []), mock.patch.object(data, 'stats', {'meshes': 0}):
                checked = set()
                data.check_mesh_project(str(project), {}, checked)
                self.assertEqual(len(data.errors), 4)
                self.assertTrue(all('vertex that is not a number' in error for error in data.errors))
                self.assertEqual(data.stats['meshes'], 1)
                data.check_mesh_project(str(project), {}, checked)
                self.assertEqual(len(data.errors), 4)
                mesh.write_text(mesh.read_text().replace('0-1', '0 -1'))
                data.errors.clear()
                data.check_mesh_project(str(project), {}, set())
                self.assertEqual(data.errors, [])

    def test_scope(self):
        self.assertEqual(scope.select(['BUILDING.md']), 'none')
        self.assertEqual(scope.select(['Orbitersdk/Space Shuttle Vessel/tests/rms_math_tests.cpp']), 'math')
        self.assertEqual(scope.select(['Orbitersdk/Space Shuttle Vessel/tests/harness/Shuttle.cpp']), 'harness')
        self.assertEqual(scope.select(['Orbitersdk/Space Shuttle Vessel/tests/check.h']), 'all')
        self.assertEqual(scope.select(['unknown']), 'all')

    def test_verified_build(self):
        sha = 'a' * 40
        run = {'id': 42, 'head_sha': sha, 'event': 'push', 'conclusion': 'success'}
        jobs = {'jobs': [{'name': 'build', 'conclusion': 'success'}, {'name': 'asan', 'conclusion': 'success'}]}
        found = {'artifacts': [{'name': 'verified-modules-v1-' + sha, 'expired': False}]}
        with mock.patch.object(scope, 'api_get', side_effect=[{'workflow_runs': [run]}, jobs, found]):
            self.assertEqual(scope.verified_run(sha), '42')
        jobs['jobs'][1]['conclusion'] = 'failure'
        with mock.patch.object(scope, 'api_get', side_effect=[{'workflow_runs': [run]}, jobs]):
            self.assertEqual(scope.verified_run(sha), '')
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root / 'Modules/Plugin').mkdir(parents=True)
            (root / 'Orbitersdk/Space Shuttle Vessel/Keyboard').mkdir(parents=True)
            (root / 'Orbitersdk/Space Shuttle Vessel/Keyboard/SSV_Keyboard_2017.vcxproj').write_text('<Project/>')
            (root / 'Orbitersdk/Space Shuttle Vessel/ExternalMDU').mkdir(parents=True)
            (root / 'Orbitersdk/Space Shuttle Vessel/ExternalMDU/SSV_MDU_2017.vcxproj').write_text('<Project/>')
            names = artifacts.required_modules(root)
            self.assertIn('Plugin/SSV_Keyboard.dll', names)
            self.assertIn('Plugin/SSV_MDU.dll', names)
            for name in names:
                (root / 'Modules' / name).write_bytes(name.encode())
            artifact = root / 'artifact'
            artifacts.create(root, artifact, sha)
            artifacts.restore(root, artifact, sha)
            with self.assertRaises(RuntimeError):
                artifacts.restore(root, artifact, 'b' * 40)
            (artifact / 'SSV_OV.dll').write_bytes(b'changed')
            with self.assertRaises(RuntimeError):
                artifacts.restore(root, artifact, sha)

    def test_process_results(self):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            stub = folder / 'stub.py'
            stub.write_text("import sys\nname=sys.argv[-1]\n"
                            "if name=='crash': sys.exit(7)\n"
                            "if name=='empty': print('1 tests, 0 checks, 0 failed')\n"
                            "elif name=='bad': print('1 tests, 3 checks, 1 failed'); sys.exit(1)\n"
                            "elif name=='exit': print('1 tests, 3 checks, 0 failed'); sys.exit(9)\n"
                            "else: print('1 tests, 3 checks, 0 failed')\n")
            for name in ('good', 'bad', 'crash', 'empty', 'exit'):
                result = workers.run_test(Path(sys.executable), stub, name, folder)
                self.assertEqual(bool(result['failed']), name != 'good')
                self.assertTrue(Path(result['log']).is_file())

    def test_asan_startup_retry_is_limited(self):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            stub = folder / 'asan-stub.py'
            stub.write_text("import os,sys\nname=sys.argv[-1]\n"
                            "assert os.environ['SSV_TEST_PROGRESS']=='1'\n"
                            "if name=='startup' and os.path.basename(os.getcwd())=='startup-retry':\n"
                            " print('START startup'); print('1 tests, 6 checks, 0 failed'); sys.exit(0)\n"
                            "if name=='in_test': print('START in_test')\n"
                            "thread='T0' if name=='thread_zero' else 'T-1'\n"
                            "print('ERROR: AddressSanitizer: access-violation on unknown address 0x00000000 (pc 0x00000000 bp 0x01dbf5e8 sp 0x01dbf170 '+thread+')')\n"
                            "print('SUMMARY: AddressSanitizer: access-violation (<unknown module>)'); sys.exit(1)\n")
            good = workers.run_test(Path(sys.executable), stub, 'startup', folder, asan=True)
            self.assertEqual((good['checks'], good['failed'], good['startup_retries']), (6, 0, 1))
            self.assertTrue(Path(good['first_attempt']['log']).is_file())
            self.assertEqual(good['first_attempt']['failed'], 1)
            self.assertIn('T-1', good['first_attempt']['output'])
            repeated = workers.run_test(Path(sys.executable), stub, 'persistent', folder, asan=True)
            self.assertEqual((repeated['checks'], repeated['failed'], repeated['startup_retries']), (0, 1, 1))
            for name, asan in [('in_test', True), ('thread_zero', True), ('normal', False)]:
                result = workers.run_test(Path(sys.executable), stub, name, folder, asan=asan)
                self.assertEqual(result['failed'], 1)
                self.assertNotIn('startup_retries', result)

    def test_incremental_plan(self):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            (folder / 'harness').mkdir()
            source = folder / 'a.cpp'
            header = folder / 'a.h'
            source.write_text('a')
            header.write_text('h')
            (folder / 'harness_sources.rsp').write_text(f'"{source}"')
            (folder / 'harness_own.rsp').write_text('')
            keys.plan(folder, [str(header)], False)
            dirty = folder / 'harness_sources_dirty.rsp'
            self.assertTrue(dirty.read_text())
            (folder / 'harness/a.obj').touch()
            (folder / 'objects-pending.json').replace(folder / 'objects.json')
            keys.plan(folder, [str(header)], False)
            self.assertFalse(dirty.read_text())
            (folder / 'objects-pending.json').replace(folder / 'objects.json')
            source.write_text('b')
            keys.plan(folder, [str(header)], False)
            self.assertTrue(dirty.read_text())
            (folder / 'objects-pending.json').replace(folder / 'objects.json')
            header.write_text('updated')
            keys.plan(folder, [str(header)], False)
            self.assertTrue(dirty.read_text())

    def test_worker_distribution(self):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            stub = folder / 'stub.py'
            stub.write_text("import sys\nname=sys.argv[-1]\n"
                            "print('1 tests, 2 checks, ' + ('1' if name=='bad' else '0') + ' failed')\n"
                            "sys.exit(name=='bad')\n")
            history = folder / 'history.json'
            registry = 'a\nbad\nc\n'
            for count in (1, 2):
                argv = ['runner', sys.executable, str(stub), '--workers', str(count), '--history', str(history)]
                with mock.patch.object(sys, 'argv', argv), mock.patch.object(workers.subprocess, 'check_output', return_value=registry):
                    self.assertEqual(workers.main(), 1)
                reports = [p for p in folder.glob('*/results.json')]
                self.assertEqual(len(reports), count)
                for report in reports:
                    rows = json.loads(report.read_text())['tests']
                    self.assertEqual(sorted(row['name'] for row in rows), ['a', 'bad', 'c'])
                    self.assertEqual(sum(row['checks'] for row in rows), 6)
                    self.assertEqual(sum(row['failed'] for row in rows), 1)


if __name__ == '__main__':
    unittest.main()
