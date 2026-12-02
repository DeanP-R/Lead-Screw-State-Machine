import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "val"))
from lifter_diagnostics import Parser, describe, diagnostic, encode


class DiagnosticProtocolTests(unittest.TestCase):
    def test_crc_recovery_and_signed_value(self):
        parser = Parser()
        invalid = bytearray(encode(0x85, 4, -10))
        invalid[8] ^= 0x40
        valid = encode(0x8A, 7, -20)
        self.assertEqual(list(parser.feed(b"noise" + invalid + valid[:3])), [])
        self.assertEqual(list(parser.feed(valid[3:])), [(0x8A, 7, -20, 0)])

    def test_names_and_snapshot_fields(self):
        self.assertIn("Communication lease expired", describe(0x85, 2, -8, 0x26))
        self.assertIn("Home candidate", diagnostic(7, 4, 0x16))
        self.assertIn("negative", diagnostic(14, 180, 255))
        self.assertIn("2.0.0", diagnostic(0, 0x020000, 0))
        self.assertIn("Duplicate", describe(0x81, 2, 0, 9))

    def test_candidate_requires_operator_reference(self):
        self.assertIn("independently", describe(0x89, 9, -25, 0))
        self.assertIn("confirm 9", describe(0x89, 9, -25, 0))


if __name__ == "__main__":
    unittest.main()
