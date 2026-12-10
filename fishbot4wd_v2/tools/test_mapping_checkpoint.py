"""Checkpoint completeness checks; partial or escaping artifact paths fail."""
from pathlib import Path
import importlib.util
import struct
import tempfile
import unittest
import zlib

from mapping_checkpoint import validate_artifacts, validate_map_yaml


@unittest.skipUnless(importlib.util.find_spec('yaml'), 'PyYAML is unavailable in this host environment')
class CheckpointArtifactsTests(unittest.TestCase):
    def fixture(self, root):
        (root/'map.yaml').write_text('image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
        (root/'map.pgm').write_bytes(b'P5\n2 2\n255\n\x00\x7f\xff\x00')
        for name in ('session.posegraph', 'session.data'):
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

    def test_malformed_yaml_is_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root/'map.yaml').write_text('image: [unterminated\n')
            with self.assertRaisesRegex(RuntimeError, 'invalid map YAML'):
                validate_map_yaml(root)

    def test_invalid_resolution_is_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root/'map.yaml').write_text('image: map.pgm\nresolution: 0\norigin: [0, 0, 0]\n')
            (root/'map.pgm').write_bytes(b'image')
            with self.assertRaisesRegex(RuntimeError, 'resolution'):
                validate_map_yaml(root)

    def test_missing_image_field_is_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root/'map.yaml').write_text('resolution: 0.05\norigin: [0, 0, 0]\n')
            with self.assertRaisesRegex(RuntimeError, 'image'):
                validate_map_yaml(root)

    def test_nonfinite_origin_is_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root/'map.yaml').write_text('image: map.pgm\nresolution: 0.05\norigin: [0, .nan, 0]\n')
            (root/'map.pgm').write_bytes(b'image')
            with self.assertRaisesRegex(RuntimeError, 'origin'):
                validate_map_yaml(root)

    def test_truncated_pgm_is_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root/'map.yaml').write_text('image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
            (root/'map.pgm').write_bytes(b'P5\n2 2\n255\n\x00')
            with self.assertRaisesRegex(RuntimeError, 'truncated'):
                validate_map_yaml(root)

    def test_threshold_order_is_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root/'map.yaml').write_text(
                'image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n'
                'free_thresh: 0.8\noccupied_thresh: 0.2\n')
            (root/'map.pgm').write_bytes(b'P5\n1 1\n255\n\x00')
            with self.assertRaisesRegex(RuntimeError, 'free_thresh'):
                validate_map_yaml(root)

    def test_valid_png_raster_is_accepted(self):
        def chunk(kind, payload):
            return (struct.pack('>I', len(payload)) + kind + payload
                    + struct.pack('>I', zlib.crc32(kind + payload) & 0xffffffff))
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            png = (b'\x89PNG\r\n\x1a\n'
                   + chunk(b'IHDR', struct.pack('>IIBBBBB', 2, 1, 8, 0, 0, 0, 0))
                   + chunk(b'IDAT', zlib.compress(b'\x00\x00\xff'))
                   + chunk(b'IEND', b''))
            (root/'map.yaml').write_text('image: map.png\nresolution: 0.05\norigin: [0, 0, 0]\n')
            (root/'map.png').write_bytes(png)
            self.assertEqual(validate_map_yaml(root)[1].name, 'map.png')

    def test_png_crc_corruption_is_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            png = (b'\x89PNG\r\n\x1a\n'
                   + struct.pack('>I', 13) + b'IHDR' + struct.pack('>IIBBBBB', 1, 1, 8, 0, 0, 0, 0)
                   + b'\x00\x00\x00\x00' + struct.pack('>I', 0))
            (root/'map.yaml').write_text('image: map.png\nresolution: 0.05\norigin: [0, 0, 0]\n')
            (root/'map.png').write_bytes(png)
            with self.assertRaisesRegex(RuntimeError, 'CRC'):
                validate_map_yaml(root)


if __name__ == '__main__':
    unittest.main()
