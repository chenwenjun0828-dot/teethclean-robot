from pathlib import Path
import unittest

from control.contracts import ControlReport
from pipeline.contracts import OutputPolicy, PipelineReport


class ContractTests(unittest.TestCase):
    def test_control_rejects_unknown_fault_code(self):
        with self.assertRaises(ValueError):
            ControlReport(backend="mock", fault_reason="unknown")

    def test_output_policy_modes(self):
        self.assertTrue(OutputPolicy(no_output=True).executes_algorithms)
        self.assertFalse(OutputPolicy(no_output=True).writes_files)
        self.assertFalse(OutputPolicy(dry_run=True).executes_algorithms)
        with self.assertRaises(ValueError):
            OutputPolicy(no_output=True, dry_run=True)

    def test_pipeline_report_serializes_path(self):
        report = PipelineReport(jaw="mandibular", output_dir=Path("outputs/run"))
        self.assertEqual(report.to_dict()["output_dir"], "outputs/run")
