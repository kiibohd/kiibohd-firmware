import json
from pathlib import Path
import tempfile
import unittest

import qualify_keystone as qk


class KeystoneQualificationTests(unittest.TestCase):
    def test_simulated_fullsize_rtic_marks_physical_gates_pending(self):
        with tempfile.TemporaryDirectory() as tmp:
            json_out = Path(tmp) / "report.json"
            md_out = Path(tmp) / "checklist.md"
            rc = qk.main([
                "fullsize",
                "--runtime", "rtic",
                "--firmware-rev", "4284ef1",
                "--layout", "ansi",
                "--dfu-transport", "signed-rust",
                "--simulate",
                "--json-out", str(json_out),
                "--checklist-out", str(md_out),
            ])
            self.assertEqual(rc, 0)
            report = json.loads(json_out.read_text())
            self.assertEqual(report["overall_status"], "pending_hardware")
            self.assertEqual(report["failed_gates"], [])
            self.assertEqual(report["board"]["pid"], "0027")
            self.assertEqual(report["board"]["dfu_pid"], "0026")
            self.assertEqual(len(report["pending_gates"]), len(qk.PHYSICAL_GATES))
            checklist = md_out.read_text()
            self.assertIn("Keystone FS (RTIC)", checklist)
            self.assertIn("pending", checklist)

    def test_simulated_tkl_rmk_with_valid_and_invalid_trace(self):
        with tempfile.TemporaryDirectory() as tmp:
            good_trace = Path(tmp) / "good.json"
            good_trace.write_text(json.dumps({"events": [{"scancode": 1, "travel": 1500}, {"scancode": 94, "travel": 3200}]}))
            rc = qk.main(["tkl", "--runtime", "rmk", "--simulate", "--trace", str(good_trace)])
            self.assertEqual(rc, 0)

            bad_trace = Path(tmp) / "bad.json"
            bad_trace.write_text(json.dumps({"events": [{"scancode": 115, "travel": 2000}]}))
            rc_bad = qk.main(["tkl", "--runtime", "rmk", "--simulate", "--trace", str(bad_trace)])
            self.assertEqual(rc_bad, 1)


if __name__ == "__main__":
    unittest.main()
