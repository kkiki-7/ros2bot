"""Checkpoint completeness checks; partial or escaping artifact paths fail."""
from pathlib import Path
import tempfile
import unittest

from mapping_checkpoint import validate_artifacts


class CheckpointArtifactsTests(unittest.TestCase):
    def fixture(self, root):
        (root/'map.yaml').write_text('image: map.pgm\nresolution: 0.05\n')
        for name in ('map.pgm', 'session.posegraph', 'session.data'):
            (root/name).write_bytes(b'synthetic test')

    def test_complete_set(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            self.fixture(root)
            self.assertEqual(len(validate_artifacts(root)), 4)

    def test_partial_graph_not_valid(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            self.fixture(root)
            (root/'session.data').unlink()
            with self.assertRaises(RuntimeError):
                validate_artifacts(root)

    def test_empty_graph_not_valid(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            self.fixture(root)
            (root/'session.posegraph').write_bytes(b'')
            with self.assertRaises(RuntimeError):
                validate_artifacts(root)

    def test_image_cannot_point_outside_checkpoint(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            sub = root/'checkpoint'
            sub.mkdir()
            self.fixture(sub)
            (root/'outside.pgm').write_bytes(b'other map')
            (sub/'map.yaml').write_text('image: ../outside.pgm\n')
            with self.assertRaises(RuntimeError):
                validate_artifacts(sub)


if __name__ == '__main__':
    unittest.main()
