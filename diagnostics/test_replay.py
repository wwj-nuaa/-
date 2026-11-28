import tempfile
import unittest
from pathlib import Path

from replay import frames


class ReplayTest(unittest.TestCase):
    def test_color_order_and_sequence(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            for i in (1, 0):
                (root / f"frame_{i:06d}.ppm").write_bytes(b"P6\n1 1\n255\n\xff\x00\x00")
            images = list(frames(root))
            self.assertEqual([p.name for p, _ in images], ["frame_000000.ppm", "frame_000001.ppm"])
            self.assertEqual(images[0][1][0, 0].tolist(), [0, 0, 255])

    def test_missing_and_corrupt_frame(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            with self.assertRaisesRegex(ValueError, "no captured frames"):
                list(frames(root))
            (root / "frame_000001.ppm").touch()
            with self.assertRaisesRegex(ValueError, "missing frame"):
                list(frames(root))
            (root / "frame_000000.ppm").touch()
            with self.assertRaisesRegex(ValueError, "cannot decode"):
                list(frames(root))


if __name__ == "__main__":
    unittest.main()

