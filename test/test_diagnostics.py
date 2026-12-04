import csv
import io
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "val"))
from lifter_diagnostics import CsvLog, Parser, Telemetry, describe, diagnostic, encode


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

    def test_csv_triplet_rollover_stream_loss_and_resume(self):
        output = io.StringIO()
        logger = CsvLog(output)
        telemetry = Telemetry(logger.record, lambda _: None)
        telemetry.reset(True, 0)
        telemetry.scale = 100
        telemetry.target = 10

        def packet_triplet(sequence, time, flags):
            telemetry.feed((0x86, sequence, 14, flags), time)
            telemetry.feed((0x87, sequence, -250, 2), time + .01)
            telemetry.feed((0x88, sequence, 0x01B40000, 6), time + .02)

        packet_triplet(255, .10, 0xF2)
        packet_triplet(0, .20, 0x82)
        telemetry.feed((0x86, 2, -1, 2), .30)
        telemetry.tick(.60)
        telemetry.tick(1.30)
        packet_triplet(3, 1.40, 2)
        logger.close()
        rows = list(csv.DictReader(io.StringIO(output.getvalue())))
        self.assertEqual([row["record"] for row in rows],
                         ["sample", "sample", "sequence_gap", "incomplete",
                          "stream_stale", "stream_resumed", "sample"])
        self.assertEqual(rows[0]["encoder_mm"], "-2.5")
        self.assertEqual(rows[0]["standoff_error_mm"], "-4")
        self.assertEqual(rows[0]["homed"], "1")
        self.assertEqual(rows[0]["distance_fresh"], "1")
        self.assertEqual(rows[1]["distance_fresh"], "")
        self.assertEqual(rows[-1]["distance_mm"], "")


if __name__ == "__main__":
    unittest.main()
