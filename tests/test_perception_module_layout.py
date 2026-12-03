"""Import boundaries and ordering regressions for perception modules."""
from pathlib import Path
import subprocess
import sys
import unittest


ROOT = Path(__file__).resolve().parents[1]


class PerceptionModuleImportTests(unittest.TestCase):
    def run_python(self, source):
        result = subprocess.run([sys.executable, '-c', source], cwd=ROOT,
                                capture_output=True, text=True, timeout=60)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)

    def test_source_data_and_math_import_without_runtime_stages(self):
        self.run_python('''
import sys
from perception.infrastructure import camera_geometry, transforms, polylines
from perception.regions import names, sources
from perception.registration import config
assert sources.REGION_ORDER is names.REGION_ORDER
assert config.PROJECT_ROOT == sources.PROJECT_ROOT
assert sources.DEFAULT_DATASET.is_dir()
for module in ('mujoco', 'pyrealsense2', 'open3d', 'PIL', 'planning', 'control',
               'perception.regions.result', 'perception.regions.frozen',
               'perception.regions.geometry', 'perception.simulation.camera'):
    assert module not in sys.modules, module
''')

    def test_artifact_io_import_does_not_load_renderer_or_sdk(self):
        self.run_python('''
import sys
from perception.infrastructure.io import load_capture, file_hash
for module in ('mujoco', 'pyrealsense2', 'open3d', 'PIL', 'perception.simulation.camera',
               'perception.registration.registration_workflow', 'planning', 'control'):
    assert module not in sys.modules, module
''')

    def test_public_region_and_session_apis_support_either_import_order(self):
        imports = ('from perception.sessions import DEFAULT_SESSION, load_session_region',
                   'from perception.regions import PreparedRegion, RegionConfig, REGIONS, REGION_ORDER')
        for order in (imports, imports[::-1]):
            with self.subTest(first=order[0]):
                self.run_python('\n'.join(order) + '''
from perception.regions.names import REGION_ORDER as names
assert REGIONS is REGION_ORDER is names
assert RegionConfig().region in names
loaded = load_session_region(DEFAULT_SESSION)
assert isinstance(loaded.prepared, PreparedRegion)
''')


if __name__ == '__main__':
    unittest.main()
