#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later

import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


class PrepareAssetsTest(unittest.TestCase):
    def test_first_build_with_demo_wad(self):
        script = Path(__file__).resolve().parents[1] / "prepare_assets.py"
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            iwad = root / "game.wad"
            iwad.write_bytes(struct.pack("<4sIIII8s", b"IWAD", 1, 12, 12, 0, b"E1M1"))
            demo = root / "run.lmp"
            demo.write_bytes(bytes([109, 0, 1, 1, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 128]))
            assets = root / "build" / "doom-assets"
            demo_wad = root / "build" / "attract.wad"

            result = subprocess.run(
                [sys.executable, str(script), str(assets), "--iwad", str(iwad),
                 "--demo", str(demo), "--demo-wad", str(demo_wad)],
                capture_output=True, text=True, check=False,
            )

            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual((assets / "doom" / "game.wad").read_bytes()[:4], b"DWZ2")
            packed = demo_wad.read_bytes()
            self.assertEqual(packed[:4], b"PWAD")
            self.assertEqual(packed[12:30], demo.read_bytes())


if __name__ == "__main__":
    unittest.main()
