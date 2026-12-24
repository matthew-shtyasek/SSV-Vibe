"""Small checks for CI selection, process failure handling and object cache."""
import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest


def load(name):
    spec = importlib.util.spec_from_file_location(name, Path(__file__).with_name(name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


scope = load('ci-scope')
workers = load('run-test-workers')
keys = load('test-build-key')


class Tools(unittest.TestCase):
    def test_scope(self):
        self.assertEqual(scope.select(['BUILDING.md']), 'none')
        self.assertEqual(scope.select(['Orbitersdk/Space Shuttle Vessel/tests/rms_math_tests.cpp']), 'math')
        self.assertEqual(scope.select(['Orbitersdk/Space Shuttle Vessel/tests/harness/Shuttle.cpp']), 'harness')
        self.assertEqual(scope.select(['Orbitersdk/Space Shuttle Vessel/tests/check.h']), 'all')
        self.assertEqual(scope.select(['unknown']), 'all')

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


if __name__ == '__main__':
    unittest.main()
